// 03 · Vận hành và chọn robot
// Tạo pose nháp, kiểm tra và gửi/hủy goal; tiếp quản một robot, jog và dừng toàn đội; đồng bộ lớp hiển thị từng robot.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using SCADA_AMR.Controls;
using SCADA_AMR.Models;
using SCADA_AMR.Networking;
using SCADA_AMR.Services;
using Timer = System.Windows.Forms.Timer;

namespace SCADA_AMR
{
    public partial class Form1
    {
        #region Khối A · Đích nháp, kiểm tra đích, gửi/hủy và trạng thái điều hướng
        private UdpControlClient controlClient;
        private OperatorStore operatorStore;
        // preview là tọa độ xem trước; thay đổi map hoặc ô nhập liệu chưa tạo action NavigateToPose.
        private MapPose preview;
        private CancellationTokenSource validationCancellation;
        private string validationContext;
        private GoalValidation draftValidation;
        private bool validationPending;
        private string validationError;
        private long validationRetryAt;
        // Hai sai số này đồng bộ cấu hình nghiệm thu Nav2/bridge: 5 cm và 0,05 rad (~2,9 độ).
        private const double ArrivalPositionTolerance = .05, ArrivalYawTolerance = .05;
        private bool updatingPose, updatingCatalog, updatingDestination;
        // Tập robot đang gửi lệnh khóa thao tác riêng từng robot; robot khác vẫn điều khiển được.
        private readonly HashSet<string> mutationsInProgress = new HashSet<string>();
        private bool mutationInProgress;
        private const string CustomDestination = "Đích tùy chọn — không tên";
        // Mỗi lần sửa bản nháp tăng revision để kết quả goal cũ không xóa bản nháp mới của người vận hành.
        private long draftRevision;
        private NamedDestination destinationToUpdate;
        private NavigationDraft dispatchedNavigation;
        // Lưu ảnh chụp bản nháp đã gửi cùng robot/bridge/command, tách khỏi dữ liệu đang được sửa trên UI.
        private sealed class NavigationDraft
        {
            public long Revision;
            public string RobotId, BridgeId, CommandId;
            public MapPose Pose;
        }
        private string catalogKey = "", selectedRobot = "robot_1";
        private readonly Dictionary<string, string> commandEventStates = new Dictionary<string, string>();
        private string SelectedRobotId { get { var robot = robotSelector.SelectedItem as RobotInfo; return robot == null ? selectedRobot : robot.Id; } }
        private string MapIdentity { get { return warehouseMap == null ? null : warehouseMap.Identity; } }
        // Khởi tạo phần điều khiển; thao tác người dùng tạo yêu cầu, không trực tiếp thay đổi trạng thái ROS.
        // Danh tính client ổn định giúp bridge nhận biết chủ sở hữu goal. Sự kiện từ client UDP
        // được chuyển về luồng UI; SessionId ngăn phản hồi của phiên cũ cập nhật màn hình.
        private void InitializeControl(string directory)
        {
            operatorStore = new OperatorStore(directory);
            // Chỉ đổi các điểm sạc cũ -90°; giữ nguyên ID, tọa độ và lịch sử chuyến.
            if (operatorStore.CanWrite)
                try { operatorStore.UpdateLegacyChargingHeadings(); }
                catch (Exception error) { StoreError(error); }
            InitializeFleetOverview();
            fleetClient = new UdpFleetClient(operatorStore.ClientId, udpClient);
            controlClient = fleetClient.GetRobot(selectedRobot).Control;
            // Không xếp một BeginInvoke cho mỗi gói: timer UI 100 ms đọc ảnh chụp mới nhất của cả đội.
            // Kết quả lệnh và nhật ký vẫn được xử lý riêng để không bỏ mất các sự kiện nghiệp vụ.
            fleetClient.NetworkUpdated += (s, e) =>
            {
                var robot = (RobotConnection)s;
                if (robot.RobotId == selectedRobot) ClientUpdated(robot.Telemetry, e);
                else OnUi(() => AddLog(e.Direction, robot.RobotId + " · " + e.Message));
            };
            fleetClient.TelemetryReceived += (s, e) =>
            {
                if (closing || e.Snapshot.SessionId != e.Robot.Telemetry.Snapshot.SessionId || !e.Robot.Telemetry.Snapshot.IsRunning) return;
                trendHistory.Add(e.Robot.RobotId, e.Snapshot);
                // Trend nhận mẫu mới; báo cáo chỉ xuất khi người vận hành yêu cầu.
            };
            if (controlClient != null)
            {
                fleetClient.Log += (s, e) => {
                    if(e.Direction!="ERROR" && e.Direction!="TIMEOUT" && e.Direction!="MANUAL")return;
                    OnUi(()=>{
                        var source=(UdpControlClient)s;
                        if(e.SessionId!=source.Snapshot.SessionId)return;
                        if(e.Direction=="MANUAL")
                        {
                            string detail=ManualReasonText(e.Message);
                            AddEvent("WARN",source.Snapshot.RobotId+" · Điều khiển tay bị chặn: "+detail);
                            if(source==jogClient && e.ManualDriveId==jogId)
                            {manualJogMessage=detail;manualJogRobot=SelectedRobotId;StopManualJog();RenderManualOperator();}
                        }
                        else AddLog(e.Direction,source.Snapshot.RobotId+" · "+e.Message);
                    });
                };
                // Sự kiện trả về kết quả được ghép bằng robot/bridge/command, không theo mục đang chọn.
                fleetClient.CommandChanged += (s, e) => OnUi(() =>
                {
                    var source = (UdpControlClient)s;
                    if (e.SessionId != source.Snapshot.SessionId) return;
                    try { if (operatorStore.UpsertTrip(e.Command, source.Snapshot.Layout == null ? MapIdentity : source.Snapshot.Layout.MapIdentity,
                        source.Snapshot.Layout == null ? loadedLayout == null ? null : loadedLayout.LayoutId : source.Snapshot.Layout.LayoutId)) RefreshTrips(); }
                    catch (Exception error) { StoreError(error); }
                    string key = e.Command.RobotId + ":" + e.Command.BridgeId + ":" + e.Command.CommandId, value = e.Command.State + ":" + e.Command.Reason, previous;
                    if (!commandEventStates.TryGetValue(key, out previous) || previous != value)
                    {
                        if (commandEventStates.Count > 500) commandEventStates.Clear();
                        commandEventStates[key] = value;
                        AddEvent(e.Command.State == "rejected" || e.Command.State == "aborted" ? "WARN" : "INFO",
                            e.Command.RobotId + " · " + e.Command.Kind + " · " + NavigationText(e.Command.State) + " · " + (e.Command.Reason == null ? "" : ReasonText(e.Command.Reason) + " · "));
                    }
                    // Ghép thay đổi trạng thái lệnh với bản nháp đã gửi, rồi vẽ lại khả năng thao tác và đường đi.
                    if (e.Command.RobotId == SelectedRobotId) NavigationCommandChanged(e.Command);
                    RenderControl();
                });
            }
            if (operatorStore.Warning != null) StoreError(new InvalidOperationException(operatorStore.Warning));
            else hints.SetToolTip(persistenceLabel, operatorStore.DirectoryPath);
            MarkUnresolved("awaiting_reconciliation"); RefreshDestinations(); RefreshTrips(); RenderControl();
        }
        // Khi nối lại, theo dõi các command chưa rõ kết quả để hỏi trạng thái từ ROS.
        // TrackCommands phục hồi việc đối chiếu; thao tác này không gửi lại lệnh navigate cũ.
        private readonly Dictionary<string, long> restoredSessions = new Dictionary<string, long>();
        private void RestoreTrackedTrips()
        {
            if (fleetClient == null || operatorStore == null) return;
            foreach (var robot in fleetClient.Connections)
            {
                if (robot.Control == null || !robot.Control.Snapshot.IsRunning) continue;
                long previous, session = robot.Control.Snapshot.SessionId;
                if (restoredSessions.TryGetValue(robot.RobotId, out previous) && previous == session) continue;
                restoredSessions[robot.RobotId] = session;
                robot.Control.TrackCommands(operatorStore.GetTrips(robot.RobotId).Where(t => !t.EndedUtc.HasValue).Select(t => new ControlCommand
                {
                    CommandId = t.CommandId, Kind = "navigate", RobotId = t.RobotId, BridgeId = t.BridgeId,
                    GoalId = t.GoalId, State = "unknown", Reason = t.Reason, CreatedUtc = t.StartedUtc, UpdatedUtc = t.UpdatedUtc,
                    Target = t.X.HasValue && t.Y.HasValue && t.Yaw.HasValue ? new MapPose { X = t.X.Value, Y = t.Y.Value, Yaw = t.Yaw.Value, Label = t.Label } : null
                }));
            }
        }
        // Mất kết nối chỉ làm mất khả năng xác minh kết quả; không được tự suy ra goal đã kết thúc.
        private void MarkUnresolved(string reason, string robotId = null)
        {
            if (operatorStore == null) return;
            try { operatorStore.MarkUnresolved(reason, robotId); RefreshTrips(); }
            catch (Exception error) { StoreError(error); }
        }
        private void StoreError(Exception error)
        {
            persistenceLabel.Text = "Lỗi lưu dữ liệu — xem nhật ký"; persistenceLabel.ForeColor = Color.Firebrick;
            hints.SetToolTip(persistenceLabel, error.Message); AddEvent("ERROR", error.Message);
        }
        // Khả năng navigate/cancel/initialpose lấy từ snapshot bridge còn mới, cùng cờ đang gửi lệnh.
        // Màn hình phân biệt goal thuộc SCADA, goal bên ngoài và dữ liệu chưa xác minh.
        private void RenderControl()
        {
            if (closing) return;
            mutationInProgress = mutationsInProgress.Contains(SelectedRobotId);
            var state = controlClient == null ? null : controlClient.Snapshot;
            bool fresh = state != null && state.IsFresh;
            // Khi trạng thái điều khiển chuyển từ mới sang cũ, kết quả chuyến đang chạy trở thành chưa xác nhận.
            operationStateLabel.Text = state == null ? "Không có danh tính điều khiển" : !state.IsRunning ? "Chưa kết nối điều khiển" : !fresh ? "Mất/chờ dữ liệu điều khiển" : NavigationText(state.State);
            operationStateLabel.ForeColor = fresh ? Color.White : Color.FromArgb(255, 212, 139);
            string operationReason = mutationInProgress ? "Đang gửi và xác nhận lệnh…" : ReasonText(state == null ? "identity_unavailable" : state.Reason);
            hints.SetToolTip(operationReasonLabel, operationReason);
            operationReasonLabel.Text = !mutationInProgress && state != null && state.Reason == "navigation_busy"
                ? "Đang điều hướng" : operationReason;
            // Header đã có trạng thái kết nối/sẵn sàng; chỉ dành dòng này cho lý do cần chú ý.
            operationReasonLabel.Visible = mutationInProgress || (!ManualControlsLocked && state != null && state.IsRunning && state.Reason != "ready" && state.Reason != "navigation_busy");
            if (trafficStatusLabel != null)
            {
                trafficStatusLabel.Text = "Giao thông: " + TrafficText(state == null ? null : state.Traffic);
                trafficStatusLabel.ForeColor = state != null && state.Traffic != null && state.Traffic.IsFresh ? Color.DarkSlateGray : Color.Gray;
                hints.SetToolTip(trafficStatusLabel, trafficStatusLabel.Text);
            }
            cancelGoalButton.Text="Hủy điều hướng · "+SelectedRobotId;
            cancelGoalButton.Enabled = fresh && state.CanCancel && !mutationInProgress;
            if (IsFactoryLayout && factorySnapshot != null && SelectedRobotAutomatic)
                cancelGoalButton.Enabled=FactoryFresh && !factoryMutating && factorySnapshot.Robots.Any(r=>r.RobotId==SelectedRobotId && r.TaskId!=null && r.Phase!="fault");
            if (!IsFactoryLayout && warehouseSnapshot != null && SelectedRobotAutomatic)
                cancelGoalButton.Enabled = WarehouseFresh && !warehouseMutating && warehouseSnapshot.Robots.Any(r => r.RobotId == SelectedRobotId && r.TaskId != null && r.Phase != "fault");
            cancelGoalButton.Enabled &= SelectedRobotControlMode!="taking_over" && !EmergencyStopHeld;
            var target = state == null ? null : state.Target;
            SetValue(targetValueLabel, target == null ? "—" : String.Format(CultureInfo.CurrentCulture, "{0:0.00}; {1:0.00} m · {2:0.0}°\n{3}", target.X, target.Y, target.Yaw * 180 / Math.PI, target.Label), fresh);
            if (state != null)
            {
                // Danh sách robot do bridge công bố. Chỉ dựng lại selector khi catalog thay đổi;
                // updatingCatalog ngăn sự kiện chọn robot chạy lại trong lúc chương trình cập nhật danh sách.
                string key = String.Join("|", fleetClient.Catalog.Select(r => r.Id + ":" + r.Name + ":" + r.Enabled));
                if (key != catalogKey)
                {
                    catalogKey = key; updatingCatalog = true;
                    string wanted = SelectedRobotId; robotSelector.Items.Clear();
                    robotSelector.Items.AddRange(fleetClient.Catalog.Cast<object>().ToArray());
                    for (int i = 0; i < robotSelector.Items.Count; i++) if (((RobotInfo)robotSelector.Items[i]).Id == wanted) robotSelector.SelectedIndex = i;
                    updatingCatalog = false;
                }
                // Đích thật và đường Nav2 lấy từ ROS được vẽ riêng với đích nháp.
                // Tuổi path độc lập tuổi control_state: ROS có thể còn trả lời nhưng đường đi đã cũ.
                bool active = state.ActiveCommandId != null || state.State == "executing" || state.State == "accepted" || state.State == "canceling";
                mapControl.SetNavigation(active && (!layoutProfilesEnabled || state.LayoutMatches) ? target : null, fresh && (!layoutProfilesEnabled || state.LayoutMatches),
                    layoutProfilesEnabled && !state.LayoutMatches ? null : state.Path, fresh && (!layoutProfilesEnabled || state.LayoutMatches) ? state.PathDisplayState : "unconfirmed");
            }
            else mapControl.SetNavigation(null, false, null, false);
            robotSelector.Enabled = true;
            RenderHeading(state, target);
            UpdatePreviewButtons(state);
            RenderOperationSummary();
            RenderManualOperator();
        }
        // Kiểm tra sơ bộ ô đích bằng occupancy map và mặt bằng vector, rồi áp dụng điều kiện
        // điều khiển bridge trả về. Kiểm tra một ô chưa bảo đảm toàn bộ đường đi của robot khả thi.
        private void UpdatePreviewButtons(ControlSnapshot state)
        {
            string reason = "Chưa chọn vị trí.";
            bool valid = preview != null && warehouseMap != null && warehouseMap.IsFree(preview.X, preview.Y, out reason);
            // Chặn tâm kệ/tường theo footprint vector, kể cả khi ảnh PGM từ scan còn ô trống bên trong vật cản.
            if (valid && mapControl.Floorplan != null && mapControl.Floorplan.IsObstacle(preview.X, preview.Y))
            { valid = false; reason = "Vị trí nằm trong kệ, tường hoặc vật cản trên mặt bằng kho."; }
            if (preview != null && warehouseMap == null) reason = "Chưa có bản đồ để kiểm tra vị trí.";
            EnsureDraftValidation(state, valid);
            bool remoteValid = draftValidation != null && draftValidation.Valid;
            if (valid)
            {
                reason = validationPending ? "Đang kiểm tra khoảng hở đích với ROS…" : draftValidation == null ?
                    (validationError ?? "Kết nối ROS để kiểm tra khoảng hở đích.") :
                    draftValidation.Valid ? "Đích hợp lệ." :
                    draftValidation.Reason == "destination_blocked" ? "Đích sát vật cản; chọn vị trí khác." : "ROS chưa có dữ liệu để kiểm tra đích.";
                if (draftValidation != null && draftValidation.ClearanceMeters.HasValue && draftValidation.RequiredClearanceMeters.HasValue)
                    reason += String.Format(CultureInfo.CurrentCulture, "\nKhoảng hở {0:0.000} m; cần ≥ {1:0.000} m.", draftValidation.ClearanceMeters, draftValidation.RequiredClearanceMeters);
            }
            // Dòng ngắn để không đẩy nút xuống dưới; số đo/lý do đầy đủ vẫn xem khi rê chuột.
            hints.SetToolTip(previewStatusLabel, reason);
            previewStatusLabel.Text = preview == null ? "Chưa chọn vị trí." : !valid ? "Vị trí không hợp lệ." :
                validationPending ? "Đang kiểm tra đích…" :
                draftValidation == null ? "Chờ ROS kiểm tra đích." : draftValidation.Valid ? "Đích hợp lệ." :
                draftValidation.Reason == "destination_blocked" ? "Đích sát vật cản; chọn lại." : "Chưa có dữ liệu kiểm tra đích.";
            previewStatusLabel.ForeColor = preview == null ? Color.DimGray : valid && remoteValid ? HealthyColor : validationPending ? WarningColor : Color.Firebrick;
            mapControl.SetPreviewValidation(preview == null ? (bool?)null : !valid ? false :
                (draftValidation == null ? (bool?)null : draftValidation.Valid));
            // Giới hạn tên tính bằng byte UTF-8, vì chữ tiếng Việt có thể chiếm nhiều byte mỗi ký tự.
            // Chỉ gửi goal khi bản nháp, phiên điều khiển và chế độ ROS đều hợp lệ.
            bool labelValid = Encoding.UTF8.GetByteCount(destinationNameTextBox.Text.Trim()) <= 64;
            sendGoalButton.Enabled = valid && remoteValid && labelValid && !mutationInProgress && state != null && state.CanNavigate;
            sendGoalButton.Enabled &= !ManualControlsLocked && !warehouseMutating && !factoryMutating;
            sendGoalButton.Enabled &= jogId==null && (SelectedOperator==null || !SelectedOperator.JogActive);
            bool named = destinationNameTextBox.Text.Trim().Length > 0 && labelValid;
            saveDestinationButton.Enabled = valid && named && operatorStore != null && operatorStore.CanWrite;
            updateDestinationButton.Enabled = saveDestinationButton.Enabled && destinationToUpdate != null;
            deleteDestinationButton.Enabled = operatorStore != null && operatorStore.CanWrite && destinationComboBox.SelectedItem is NamedDestination;
            hints.SetToolTip(updateDestinationButton, destinationToUpdate == null ? "Chọn điểm đã lưu để cập nhật." : "Chủ động ghi tên và tọa độ đang xem trước vào điểm đã lưu “" + destinationToUpdate.Name + "”.");

        }
        // Khóa ngữ cảnh gồm robot, pose, map và phiên UDP. Nhãn không ảnh hưởng hình học đích.
        // Timer giao diện có thể gọi nhiều lần nhưng chỉ một truy vấn được tạo cho mỗi ngữ cảnh.
        private string DraftValidationContext(ControlSnapshot state)
        {
            if (preview == null || state == null) return null;
            return String.Join("|", SelectedRobotId, state.SessionId.ToString(CultureInfo.InvariantCulture), state.BridgeId ?? "",
                MapIdentity ?? "", ((int)mapControl.InteractionMode).ToString(CultureInfo.InvariantCulture),
                preview.X.ToString("R", CultureInfo.InvariantCulture), preview.Y.ToString("R", CultureInfo.InvariantCulture), preview.Yaw.ToString("R", CultureInfo.InvariantCulture));
        }
        private void CancelDraftValidation()
        {
            if (validationCancellation != null) { validationCancellation.Cancel(); validationCancellation.Dispose(); validationCancellation = null; }
            validationContext = null; draftValidation = null; validationPending = false; validationError = null; validationRetryAt = 0;
        }
        private void EnsureDraftValidation(ControlSnapshot state, bool eligible)
        {
            string context = eligible && state != null && state.IsRunning && state.IsFresh ? DraftValidationContext(state) : null;
            if (context == validationContext && !(context != null && !validationPending && (draftValidation == null || draftValidation.Reason == "validation_unavailable") &&
                validationRetryAt != 0 && Stopwatch.GetTimestamp() >= validationRetryAt)) return;
            CancelDraftValidation();
            if (context == null) return;
            validationContext = context; validationPending = true;
            validationCancellation = new CancellationTokenSource();
            var client = controlClient; var pose = ControlWire.Copy(preview); var token = validationCancellation.Token;
            _ = ValidateDraftAfterDelay(client, pose, context, token);
        }
        private async Task ValidateDraftAfterDelay(UdpControlClient client, MapPose pose, string context, CancellationToken token)
        {
            try
            {
                // Gom thay đổi kéo chuột/nhập số trong 300 ms để không tạo gói UDP theo từng pixel.
                await Task.Delay(300, token);
                var result = await client.ValidateGoalAsync(pose.X, pose.Y, pose.Yaw, token);
                if (closing || token.IsCancellationRequested || client != controlClient || context != validationContext || context != DraftValidationContext(client.Snapshot)) return;
                draftValidation = result; validationPending = false; validationError = null;
                validationRetryAt = result.Reason == "validation_unavailable" ? Stopwatch.GetTimestamp() + Stopwatch.Frequency : 0;
            }
            catch (OperationCanceledException) { return; }
            catch (Exception error)
            {
                if (closing || token.IsCancellationRequested || context != validationContext || client != controlClient) return;
                validationPending = false; validationError = "Chưa kiểm tra được đích: " + error.Message;
                // Lỗi UDP tạm thời được hỏi lại sau 1 giây; không khóa bản nháp mãi vì mất một phản hồi.
                validationRetryAt = Stopwatch.GetTimestamp() + Stopwatch.Frequency;
            }
            RenderControl();
        }
        private static double WrappedAngle(double angle) { return Math.Atan2(Math.Sin(angle), Math.Cos(angle)); }
        private void RenderHeading(ControlSnapshot state, MapPose target)
        {
            // Sau khi tới đích, bridge bỏ active target. Giữ góc của đúng lệnh navigate cuối cùng để đối chiếu.
            // Không dùng chuyến cũ khi robot đang initial_pose, chạy goal bên ngoài hoặc bridge đã thay đổi.
            if (target == null && state != null && state.ActiveCommandId == null && state.Owner != "external" &&
                (state.State == "idle" || state.State == "succeeded") && controlClient != null)
            {
                var last = controlClient.GetKnownCommand(state.LastCommandId);
                if (last != null && last.Kind == "navigate" && last.IsTerminal && last.RobotId == state.RobotId && last.BridgeId == state.BridgeId)
                    target = last.Target;
            }
            var telemetry = udpClient.Telemetry;
            var pose = telemetry == null || telemetry.Packet == null ? null : telemetry.Packet.Pose;
            bool fresh = state != null && state.IsFresh && pose != null && telemetry.Packet.BridgeId == state.BridgeId && pose.X.HasValue && pose.Y.HasValue && pose.Yaw.HasValue && SourceFresh(telemetry, pose.State, pose.AgeMilliseconds);
            string text = "Hướng đích / thực tế / sai số: —";
            if (fresh && target != null)
            {
                double error = WrappedAngle(target.Yaw - pose.Yaw.Value);
                bool near = Math.Sqrt(Math.Pow(target.X - pose.X.Value, 2) + Math.Pow(target.Y - pose.Y.Value, 2)) <= ArrivalPositionTolerance;
                bool aligning = near && Math.Abs(error) > ArrivalYawTolerance && (state.State == "executing" || state.State == "accepted");
                text = String.Format(CultureInfo.CurrentCulture, "Đích {0:0.0}° · thực tế {1:0.0}° · lệch {2:+0.0;-0.0;0.0}°{3}", target.Yaw * 180 / Math.PI, pose.Yaw.Value * 180 / Math.PI, error * 180 / Math.PI, aligning ? "\nĐang chỉnh hướng tại đích" : "");
            }
            headingValueLabel.Text = text;
            headingValueLabel.ForeColor = fresh ? Color.DarkSlateGray : Color.Gray;
        }
        // Sao chép pose vào bản nháp và đồng bộ các ô nhập liệu; updatingPose chặn ValueChanged
        // đệ quy. UI dùng độ, còn pose gửi ROS giữ yaw theo radian.
        private void SetPreview(MapPose pose)
        {
            draftRevision++;
            preview = pose == null ? null : new MapPose { X = pose.X, Y = pose.Y, Yaw = pose.Yaw, Label = pose.Label };
            updatingPose = true;
            if (pose != null)
            {
                targetXNumeric.Value = Bound(pose.X, targetXNumeric); targetYNumeric.Value = Bound(pose.Y, targetYNumeric);
                targetYawNumeric.Value = Bound(pose.Yaw * 180 / Math.PI, targetYawNumeric);
            }
            updatingPose = false; mapControl.SetPreview(operationTabs.SelectedTab==manualOperationsTab ? preview : null); RenderControl();
        }
        private static decimal Bound(double value, NumericUpDown input) { return Math.Min(input.Maximum, Math.Max(input.Minimum, (decimal)value)); }
        // Nhấn/kéo trên bản đồ chỉ tạo bản nháp mới và bỏ liên kết với điểm đích đã lưu.
        private void MapPosePreviewChanged(object sender, PosePreviewEventArgs e)
        { ClearDestinationBinding(false); SetPreview(e.Pose); }
        // Sửa tọa độ tạo đích nháp không tên; chương trình không tự gửi goal khi giá trị thay đổi.
        // Nếu đang xem điểm đã lưu, mục tiêu cập nhật vẫn được giữ cho thao tác cập nhật chủ động.
        private void NumericPoseChanged(object sender, EventArgs e)
        {
            if (updatingPose) return;
            // Keep an explicit update target for numeric editing, while the navigation
            // draft becomes unnamed. Map clicks/custom selection discard that target.
            ClearDestinationBinding(true);
            SetMapGoalSelection(true);
            SetPreview(new MapPose { X = (double)targetXNumeric.Value, Y = (double)targetYNumeric.Value, Yaw = (double)targetYawNumeric.Value * Math.PI / 180 });
        }
        // Hai tab chỉ đổi góc nhìn. Chạy/tiếp quản vẫn là lệnh tường minh gửi ROS.
        private void OperationTabChanged(object sender, EventArgs e)
        {
            StopManualJog();
            SetMapGoalSelection(false);
            mapControl.SetPreview(operationTabs.SelectedTab==manualOperationsTab ? preview : null);
            RenderControl();
        }
        private void SetMapGoalSelection(bool enabled)
        {
            enabled &= operationTabs.SelectedTab==manualOperationsTab;
            mapControl.InteractionMode=enabled ? MapInteractionMode.Goal : MapInteractionMode.Pan;
            selectGoalButton.BackColor=enabled ? Color.FromArgb(209,231,247) : Color.FromArgb(235,241,247);
            hints.SetToolTip(selectGoalButton,enabled ? "Nhấn/kéo trên map để đặt vị trí và hướng. Bấm lại để dịch map; Esc bỏ nháp." : "Bấm để tạo đích nháp trên map, chưa gửi lệnh điều hướng.");
        }
        private void PositionMapOverlay()
        {
            if(mapOverlayTools!=null)mapOverlayTools.Location=new Point(
                Math.Max(4,operationsSplit.Panel1.ClientSize.Width-mapOverlayTools.Width-8),8);
        }
        private void SetMapExpanded(bool expanded)
        {
            if(operationsSplit.Panel2Collapsed==expanded)return;
            if(expanded)
            {
                cancelButtonIndex=operationsPanel.Controls.GetChildIndex(cancelGoalButton);
                mapOverlayTools.Controls.Add(cancelGoalButton);mapOverlayTools.Controls.SetChildIndex(cancelGoalButton,0);
                cancelGoalButton.Width=194;cancelGoalButton.Height=30;cancelGoalButton.Margin=new Padding(0,0,4,0);
            }
            else
            {
                operationsPanel.Controls.Add(cancelGoalButton);
                operationsPanel.Controls.SetChildIndex(cancelGoalButton,Math.Min(cancelButtonIndex,operationsPanel.Controls.Count-1));
                cancelGoalButton.Margin=Padding.Empty;FitSidebarWidths(operationsPanel);
            }
            operationsSplit.Panel2Collapsed=expanded;
            mapOverlayTools.Visible=expanded;PositionMapOverlay();mapOverlayTools.BringToFront();
        }
        private void ClearPreview() { ClearDestinationBinding(false); SetPreview(null); }
        // Bỏ tên/liên kết của đích điều hướng nháp; preserveUpdateTarget chỉ giữ đối tượng cập nhật điểm đã lưu.
        private void ClearDestinationBinding(bool preserveUpdateTarget)
        {
            updatingDestination = true;
            if (!preserveUpdateTarget) destinationToUpdate = null;
            destinationComboBox.SelectedIndex = destinationComboBox.Items.Count == 0 ? -1 : 0;
            destinationNameTextBox.Text = "";
            updatingDestination = false;
        }
        // Sửa tên cũng là sửa bản nháp: tăng revision để hoàn tất goal cũ không xóa tên vừa nhập.
        private void DestinationNameChanged(object sender, EventArgs e)
        {
            if (updatingDestination) return;
            draftRevision++;
            if (preview != null)
            {
                preview = new MapPose { X = preview.X, Y = preview.Y, Yaw = preview.Yaw, Label = destinationNameTextBox.Text.Trim() };
                mapControl.SetPreview(operationTabs.SelectedTab==manualOperationsTab ? preview : null);
            }
            RenderControl();
        }
        // Chụp đồng thời robot, bridge, tọa độ, yaw và nhãn trước await; những lần sửa UI sau đó
        // chỉ ảnh hưởng bản nháp cho chuyến tiếp theo, không đổi dữ liệu command đã gửi.
        private MapPose CaptureNavigationDraft()
        {
            // Freeze all values together before the asynchronous send. Subsequent
            // preview/name edits affect only a future trip, never this command.
            var pose = new MapPose { X = preview.X, Y = preview.Y, Yaw = preview.Yaw, Label = destinationNameTextBox.Text.Trim() };
            dispatchedNavigation = new NavigationDraft { Revision = draftRevision, RobotId = SelectedRobotId,
                BridgeId = controlClient == null ? null : controlClient.Snapshot.BridgeId, Pose = pose };
            return new MapPose { X = pose.X, Y = pose.Y, Yaw = pose.Yaw, Label = pose.Label };
        }
        // Chỉ xử lý kết quả khớp robot, command_id và bridge_id của bản nháp đã gửi.
        // Ghép command mới bằng trạng thái awaiting_ack và cùng đích trước khi chấp nhận các cập nhật tiếp theo.
        private void NavigationCommandChanged(ControlCommand command)
        {
            var sent = dispatchedNavigation;
            if (sent == null || command.Kind != "navigate" || command.RobotId != sent.RobotId) return;
            if (sent.CommandId == null)
            {
                if (command.State != "unknown" || command.Reason != "awaiting_ack" || !SameTarget(command.Target, sent.Pose)) return;
                sent.CommandId = command.CommandId; sent.BridgeId = command.BridgeId;
            }
            if (command.CommandId != sent.CommandId || command.BridgeId != sent.BridgeId) return;
            // Đến đích chỉ xóa tên/selection của bản nháp đã gửi nếu người vận hành chưa sửa bản nháp mới.
            // Giữ tọa độ để tiện xem lại; canceled/aborted không được xem là đến đích.
            if (command.State == "succeeded" && sent.Revision == draftRevision)
            {
                // Clear the dispatched name only. Preserve coordinates and any
                // newer draft (including an intentional edit of its name).
                ClearDestinationBinding(false);
                if (preview != null)
                {
                    preview = new MapPose { X = preview.X, Y = preview.Y, Yaw = preview.Yaw };
                    mapControl.SetPreview(preview);
                }
                draftRevision++;
            }
            if (command.IsTerminal) dispatchedNavigation = null;
        }
        // Đối chiếu pose với sai số nhỏ và nhãn chính xác để ghép đúng bản nháp với command khởi tạo.
        private static bool SameTarget(MapPose a, MapPose b)
        { return a != null && b != null && Math.Abs(a.X - b.X) < .000001 && Math.Abs(a.Y - b.Y) < .000001 && Math.Abs(a.Yaw - b.Yaw) < .000001 && String.Equals(a.Label ?? "", b.Label ?? "", StringComparison.Ordinal); }
        // Chỉ nút Gửi đích mới gọi NavigateAsync: UDP bridge chuyển yêu cầu thành action NavigateToPose của Nav2.
        private async void sendGoalButton_Click(object sender, EventArgs e)
        {
            if (!sendGoalButton.Enabled || preview == null) return;
            var pose = CaptureNavigationDraft();
            var client = controlClient;
            await RunControl(() => client.NavigateAsync(pose.X, pose.Y, pose.Yaw, pose.Label));
        }
        // Nút hủy gửi yêu cầu cancel cho goal được client sở hữu; đóng socket là thao tác khác với hủy goal.
        private async void cancelGoalButton_Click(object sender, EventArgs e)
        {
            if (!cancelGoalButton.Enabled) return;
            if (IsFactoryLayout && factorySnapshot != null && SelectedRobotAutomatic)
                await SendFactoryAction("auto_cancel");
            else if (warehouseSnapshot != null && SelectedRobotAutomatic)
                await SendWarehouseAction("auto_cancel");
            else { var client = controlClient; await RunControl(() => client.CancelAsync()); }
        }
        // Chỉ cho một thao tác thay đổi trạng thái chạy tại một thời điểm; await giữ UI đáp ứng.
        // Lỗi gửi/timeout được báo là chưa xác nhận, vì mất ACK chưa chứng minh ROS đã từ chối lệnh.
        // Ở bản nhiều robot, giới hạn thao tác áp dụng cho robot đang chọn qua mutationsInProgress.
        private async Task RunControl(Func<Task<ControlCommand>> execute)
        {
            if (mutationInProgress) return;
            string robotId = SelectedRobotId; mutationsInProgress.Add(robotId); RenderControl();
            try { await execute(); }
            catch (Exception error) { if (!closing) AddEvent("ERROR", "Lệnh chưa xác nhận: " + error.Message); }
            finally { mutationsInProgress.Remove(robotId); if (!closing) RenderControl(); }
        }
        // Đổi robot sẽ đóng phiên cũ, xóa vệt/nháp rồi mở lại nếu đang kết nối,
        // giúp telemetry và lệnh mới cùng trỏ về robot được chọn trong catalog.
        // Lưu ý bản nhiều robot hiện tại: đổi lựa chọn chỉ đổi tham chiếu client đang hiển thị.
        // Các socket của robot khác vẫn chạy; code dưới đây không Stop/Start lại kết nối đội robot.
        private void RobotSelectionChanged(object sender, EventArgs e)
        {
            if (updatingCatalog || SelectedRobotId == selectedRobot) return;
            var robot = robotSelector.SelectedItem as RobotInfo;
            if (robot == null || !robot.Enabled) return;
            var connection = fleetClient.GetRobot(robot.Id);
            if (connection == null) return;
            StopManualJog();operatorPollAt=0;
            selectedRobot = robot.Id; udpClient = connection.Telemetry; controlClient = connection.Control;
            displayedRevision = -1; clientSession = -1; displayedTelemetryKey = null;
            mapControl.RobotId = selectedRobot; ClearPreview(); RefreshDestinations(); RefreshTrips();
            RenderSnapshot(udpClient.Snapshot); RenderTelemetry(udpClient.Telemetry); RenderControl(); RenderFleet(); RenderDataDashboard(); RenderWarehouse();
        }
        // Danh sách điểm đã lưu được lọc theo cả robot và MapIdentity để tránh dùng nhầm tọa độ.
        private void RefreshDestinations()
        {
            if (operatorStore == null) return;
            updatingDestination = true;
            destinationComboBox.Items.Clear();
            destinationComboBox.Items.Add(CustomDestination);
            destinationComboBox.Items.AddRange(operatorStore.GetDestinations(SelectedRobotId, MapIdentity).Cast<object>().ToArray());
            destinationComboBox.SelectedIndex = 0;
            destinationToUpdate = null;
            updatingDestination = false;
        }
        // Chọn điểm đã lưu chỉ nạp tọa độ và hướng vào bản nháp; vẫn phải bấm gửi để ROS thực hiện.
        private void DestinationSelected(object sender, EventArgs e)
        {
            if (updatingDestination) return;
            var item = destinationComboBox.SelectedItem as NamedDestination;
            if (item == null)
            {
                ClearDestinationBinding(false);
                SetPreview(preview == null ? null : new MapPose { X = preview.X, Y = preview.Y, Yaw = preview.Yaw });
                return;
            }
            destinationToUpdate = item;
            updatingDestination = true; destinationNameTextBox.Text = item.Name; updatingDestination = false;
            SetMapGoalSelection(true);
            SetPreview(new MapPose { X = item.X, Y = item.Y, Yaw = item.Yaw, Label = item.Name });
        }
        // Lưu mới tạo ID điểm khác; cập nhật chỉ sửa điểm đã chọn rõ ràng, không tự sửa theo chuyến đi.
        private void SaveDestination(bool update)
        {
            if (operatorStore == null || preview == null) return;
            var existing = destinationToUpdate;
            if (update && existing == null) return;
            try
            {
                string name = destinationNameTextBox.Text.Trim();
                operatorStore.SaveDestination(update ? existing.Id : null, SelectedRobotId, MapIdentity, name, preview);
                RefreshDestinations();
                // Preserve an explicit saved selection after Save/Update without
                // replacing the current preview with old persisted coordinates.
                var saved = destinationComboBox.Items.Cast<object>().OfType<NamedDestination>().FirstOrDefault(x => x.Name == name);
                if (saved != null) { updatingDestination = true; destinationComboBox.SelectedItem = saved; updatingDestination = false; destinationToUpdate = saved; }
                RenderControl(); AddEvent("INFO", "Đã lưu điểm đích: " + name);
            }
            catch (Exception error) { AddEvent("ERROR", error.Message); }
        }
        private void DeleteDestination(object sender, EventArgs e)
        {
            var existing = destinationComboBox.SelectedItem as NamedDestination;
            if (existing == null) return;
            if (MessageBox.Show(this, "Xóa điểm đích “" + existing.Name + "”?", "Điểm đích", MessageBoxButtons.YesNo, MessageBoxIcon.Question) != DialogResult.Yes) return;
            try { operatorStore.DeleteDestination(existing.Id); RefreshDestinations(); ClearDestinationBinding(false); RenderControl(); }
            catch (Exception error) { StoreError(error); }
        }
        // Chỉ sao chép pose map còn mới của robot vào bản nháp; pose cũ hoặc thiếu không được dùng.

        private void RefreshTrips()
        {
            if(operatorStore==null || tripListView==null)return;
            if(mainTabs.SelectedTab!=historyTab || historySections.SelectedIndex!=0){historyTripsDirty=true;return;}
            historyTripsDirty=false;
            SyncHistoryRobots();var trips=FilteredTripRows();tripListView.BeginUpdate();tripListView.Items.Clear();int i=0;
            foreach(var t in trips)
            {
                var row=new ListViewItem(new[]{(++i).ToString(),t.Robot,t.Mode,t.Route,TimeText(t.Start),TimeText(t.End),DurationText(t.Duration),t.Result});
                row.ForeColor=t.End==null ? WarningColor : HealthyColor;row.Tag=t;tripListView.Items.Add(row);
            }
            tripListView.EndUpdate();tripCountLabel.Text="Lịch sử chuyến · "+(FilterValue(tripRobotFilter)??"Toàn đội")+" · "+trips.Count+" chuyến";
            persistenceLabel.Text="Ngày/giờ thực theo máy tính · Chuyến cũ có s MP giữ thời gian mô phỏng · Mốc thiếu để trống";
        }
        private static string DurationText(object duration)
        {
            if(duration==null)return "—";
            double seconds=Convert.ToDouble(duration);var span=TimeSpan.FromSeconds(seconds);
            return seconds<60 ? seconds.ToString("0.0")+" s" : seconds<3600 ?
                String.Format("{0:0} phút {1:00} giây",Math.Floor(span.TotalMinutes),span.Seconds) :
                String.Format("{0:0} giờ {1:00} phút",Math.Floor(span.TotalHours),span.Minutes);
        }
        private async void ExportTrips(object sender, EventArgs e)
        { await ExportReport("Lich_su_"+(FilterValue(tripRobotFilter)??"toan_doi"),TripSheet()); }

        // Đổi mã lý do từ bridge thành hướng dẫn kiểm tra Nav2, AMCL, odom và /clock trên UI.
        // Các lý do chặn lệnh phản ánh trạng thái ROS đã xác minh, không chỉ tình trạng socket UDP.
        private static string ReasonText(string reason)
        {
            switch (reason)
            {
                // Các mã ROS mô tả chặng thoát biên riêng; đích của chuyến vẫn giữ nguyên.
                case "padding_escape": return "Đang đi chậm ra khỏi biên đệm vật cản";
                case "padding_escape_waiting": return "Chờ quyền cho đoạn thoát biên đệm";
                case "padding_escape_stopping": return "Đã ra khỏi biên đệm, đang chờ robot dừng";
                case "padding_escape_replanning": return "Đang tìm lại đường tới đích gốc sau khi thoát biên";
                case "padding_escape_unavailable": return "Không có đoạn thoát biên an toàn — cần người vận hành";
                case "padding_escape_timeout": return "Thoát biên quá thời hạn — đã yêu cầu robot dừng";
                case "start_static_blocked": return "Vị trí bắt đầu không đủ khoảng hở với vật cản tĩnh";
                case "stopping_for_replan": case "waiting_for_stop": return "Đang xác nhận robot dừng trước khi tìm đường lại";
                case "automatic_mode": return "Đang ở chế độ tự động; dùng điều khiển Auto hoặc tiếp quản thủ công.";
                case "ready": case "": case null: return "Sẵn sàng. Chọn bản nháp rồi bấm gửi để điều khiển.";
                case "not_connected": return "Kết nối ở tab Đường truyền UDP. Ngắt kết nối không hủy goal robot.";
                case "control_state_stale": return "Chưa có trạng thái điều khiển mới. Robot tiếp tục goal đã nhận; đang chờ đồng bộ.";
                case "identity_unavailable": return "Không đọc/lưu được client ID. Xem lỗi dữ liệu cục bộ.";
                case "awaiting_ack": return "Đang chờ xác nhận yêu cầu; chưa kết luận kết quả chuyến.";
                case "synchronizing": return "Đang đối chiếu trạng thái sau thao tác.";
                case "lease_renewing": return "Đang cập nhật quyền gửi; chờ phản hồi mới từ ROS.";
                case "lease_expired": return "Quyền gửi đã hết hạn; chờ phản hồi mới từ ROS.";
                case "external_goal": return "Có goal bên ngoài SCADA. Chờ hoàn tất hoặc hủy tại RViz.";
                case "busy": case "navigation_busy": return "Robot đang có chuyến. Chỉ xem trước đích khác; hủy và chờ dừng trước khi gửi.";
                case "robot_moving": case "not_stationary": case "robot_not_stopped": return "Chờ robot đứng yên và odom mới trước khi gửi.";
                case "odom_stale": return "Odometry đã cũ; chưa xác minh được robot đứng yên.";
                case "map_missing": return "Chưa nhận map từ ROS. Kiểm tra map_server.";
                case "amcl_inactive": return "AMCL chưa active; chờ Nav2 khởi tạo.";
                case "nav2_inactive": return "Các node Nav2 chưa sẵn sàng; xem log ROS.";
                case "action_unavailable": return "Chưa có action NavigateToPose; kiểm tra bt_navigator.";
                case "status_syncing": return "Đang đồng bộ trạng thái goal từ ROS.";
                case "awaiting_command_reconciliation": return "Đang đối chiếu lệnh chưa rõ kết quả; không tự tạo chuyến mới.";
                case "initial_pose_pending": return "Chờ xác nhận pose. Nếu quá hạn, kiểm tra AMCL rồi chủ động đặt lại pose.";
                case "pose_unavailable": case "pose_stale": return "Pose map chưa mới. Kiểm tra AMCL hoặc đặt 2D Pose Estimate.";
                case "clock_not_advancing": return "Clock mô phỏng chưa tiến. Kiểm tra Gazebo đang pause hay mất /clock.";
                case "waiting_amcl": case "waiting_amcl_pose": return "Đã gửi pose; chờ AMCL và TF mới. Kiểm tra lidar/map trong RViz.";
                case "bridge_changed": return "Bridge đã đổi phiên; không tự phát lại lệnh cũ.";
                default: return "Trạng thái ROS: " + reason;
            }
        }
        #endregion

        #region Khối B · Tiếp quản, tiến/lùi/quay và dừng toàn đội
        private GroupBox manualJogGroup;
        private Label manualOwnerLabel,emergencyStateLabel;
        private Button emergencyStopButton,emergencyResetButton;
        private readonly System.Collections.Generic.List<Button> jogButtons=new System.Collections.Generic.List<Button>();
        private Timer jogTimer;
        private string jogId,jogRobot;
        private double jogLinear,jogAngular;
        private UdpControlClient jogClient;
        private Button heldJogButton;
        private bool jogSending,operatorPolling,emergencySending,emergencyResetSending,operatorMutating,emergencyKnownStopped,emergencyRequestPending;
        private long operatorPollAt;
        private string operatorPollRobot,pendingFleetStopId;
        private OperatorControlState fleetSafetyState;
        private readonly System.Collections.Generic.HashSet<string> retiredControlEpochs=new System.Collections.Generic.HashSet<string>();

        private OperatorControlState SelectedOperator {get{var s=controlClient==null ? null : controlClient.OperatorState;return s!=null && s.RobotId==SelectedRobotId ? s : null;}}
        private string SelectedRobotControlMode
        {
            get {
                var op=SelectedOperator;if(op!=null && op.IsFresh)return op.ControlMode;
                if(IsFactoryLayout) {
                    var row=factorySnapshot==null ? null : factorySnapshot.Robots.FirstOrDefault(r=>r.RobotId==SelectedRobotId);
                    return row!=null && row.ControlMode!=null ? row.ControlMode : factorySnapshot!=null && factorySnapshot.Mode=="manual" ? "manual" : "auto";
                }
                var regular=warehouseSnapshot==null ? null : warehouseSnapshot.Robots.FirstOrDefault(r=>r.RobotId==SelectedRobotId);
                return regular!=null && regular.ControlMode!=null ? regular.ControlMode : warehouseSnapshot!=null && warehouseSnapshot.Mode!="manual" ? "auto" : "manual";
            }
        }
        private bool EmergencyStopHeld {get{var op=SelectedOperator;return emergencyRequestPending || emergencyKnownStopped || fleetSafetyState==null && op!=null && op.IsFresh && op.EmergencyStop;}}
        private void ObserveFleetSafety(OperatorControlState op)
        {
            if(op==null || !op.IsFresh)return;
            // Epoch chung cho toàn đội, khác bridge_id riêng của từng robot.
            // Đổi robot không được dùng cache revision cũ để xóa khóa dừng mới.
            if(op.ControlEpoch==null) {if(fleetSafetyState==null && op.EmergencyStop)emergencyKnownStopped=true;return;}
            if(retiredControlEpochs.Contains(op.ControlEpoch))return;
            if(fleetSafetyState!=null) {
                if(fleetSafetyState.ControlEpoch==op.ControlEpoch) {
                    if(op.Revision<fleetSafetyState.Revision ||
                        op.Revision==fleetSafetyState.Revision && op.ReceivedAtTicks<fleetSafetyState.ReceivedAtTicks)return;
                } else retiredControlEpochs.Add(fleetSafetyState.ControlEpoch);
            }
            fleetSafetyState=op.Copy();emergencyKnownStopped=op.EmergencyStop;
            if(op.EmergencyStop && (!emergencyRequestPending || op.StopId==pendingFleetStopId))emergencyRequestPending=false;
        }
        private bool SelectedRobotAutomatic {get{return SelectedRobotControlMode=="auto";}}
        private void InitializeManualOperator()
        {
            manualOwnerLabel=MakeLabel("Chờ quyền điều khiển robot đang chọn","manualOwnerLabel");
            manualOwnerLabel.Size=new Size(280,18);manualOwnerLabel.Margin=Padding.Empty;
            operationsPanel.Controls.Add(manualOwnerLabel);operationsPanel.Controls.SetChildIndex(manualOwnerLabel,1);
            manualJogGroup=new GroupBox {Name="manualJogGroup",Text="GIỮ NÚT · 0,08 m/s · 0,4 rad/s",Width=280,Height=54,Margin=Padding.Empty,Padding=new Padding(3,0,3,1)};
            var grid=new TableLayoutPanel {Dock=DockStyle.Fill,ColumnCount=4,RowCount=1,Margin=Padding.Empty};
            for(int i=0;i<4;i++)grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,25));
            grid.RowStyles.Add(new RowStyle(SizeType.Percent,100));
            grid.Controls.Add(JogButton("Tiến","manualForwardButton","up",.08,0.0),0,0);
            grid.Controls.Add(JogButton("Lùi","manualReverseButton","down",-.08,0.0),1,0);
            grid.Controls.Add(JogButton("Quay trái","manualLeftButton","turn_left",0.0,.4),2,0);
            grid.Controls.Add(JogButton("Quay phải","manualRightButton","turn_right",0.0,-.4),3,0);
            manualJogGroup.Controls.Add(grid);operationsPanel.Controls.Add(manualJogGroup);operationsPanel.Controls.SetChildIndex(manualJogGroup,2);
            hints.SetToolTip(manualJogGroup,"Giữ để chạy; nhả chuột, đổi robot/tab hoặc mất tiêu điểm sẽ dừng. Hủy đích Nav2 trước khi dùng nút vận tốc.");
            jogTimer=new Timer {Interval=100};jogTimer.Tick+=async(s,e)=>await SendJogPulse();
            Deactivate+=(s,e)=>StopManualJog();mainTabs.SelectedIndexChanged+=(s,e)=>StopManualJog();
            manualTakeoverButton.Click+=async(s,e)=>await ToggleSelectedManual();
            emergencyStopButton=MakeButton("","emergencyStopButton",52);
            emergencyStopButton.Height=46;emergencyStopButton.Dock=DockStyle.Fill;emergencyStopButton.Margin=new Padding(4,0,0,0);
            emergencyStopButton.AccessibleName="Dừng khẩn cấp toàn đội";
            emergencyStopButton.BackColor=Color.FromArgb(192,35,41);emergencyStopButton.ForeColor=Color.White;
            emergencyStopButton.Font=new Font(Font.FontFamily,9,FontStyle.Bold);
            emergencyStopButton.FlatAppearance.BorderColor=Color.FromArgb(192,35,41);
            emergencyStopButton.Image=UiIcons.Create("stop",Color.White,26);emergencyStopButton.ImageAlign=ContentAlignment.MiddleCenter;
            emergencyStopButton.TextImageRelation=TextImageRelation.Overlay;
            emergencyStopButton.Disposed+=(s,e)=>emergencyStopButton.Image.Dispose();
            emergencyStateLabel=MakeLabel("Dừng toàn đội: chờ xác nhận ROS","emergencyStateLabel");emergencyStateLabel.Size=new Size(280,18);emergencyStateLabel.Margin=Padding.Empty;emergencyStateLabel.Visible=false;
            emergencyResetButton=MakeButton("Nhả dừng khẩn","emergencyResetButton",280);emergencyResetButton.Height=30;emergencyResetButton.Margin=new Padding(0,0,0,4);
            // Gom tiêu đề và icon vào cùng một hàng để giữ map và bảng gọn.
            var safetyHeader=new TableLayoutPanel {Name="automaticSafetyHeader",Width=280,Height=48,
                ColumnCount=2,RowCount=1,Margin=new Padding(0,0,0,4),Padding=Padding.Empty};
            safetyHeader.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            safetyHeader.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,56));
            safetyHeader.RowStyles.Add(new RowStyle(SizeType.Percent,100));
            var caption=automaticOperationsPanel.Controls["autoOperationsCaption"];
            caption.Dock=DockStyle.Fill;caption.Margin=Padding.Empty;
            safetyHeader.Controls.Add(caption,0,0);safetyHeader.Controls.Add(emergencyStopButton,1,0);
            automaticOperationsPanel.Controls.Add(safetyHeader);automaticOperationsPanel.Controls.SetChildIndex(safetyHeader,0);
            automaticOperationsPanel.Controls.Add(emergencyStateLabel);automaticOperationsPanel.Controls.SetChildIndex(emergencyStateLabel,1);
            automaticOperationsPanel.Controls.Add(emergencyResetButton);automaticOperationsPanel.Controls.SetChildIndex(emergencyResetButton,2);
            emergencyStopButton.Click+=async(s,e)=>await StopAllRobots();emergencyResetButton.Click+=async(s,e)=>await ResetAllRobotsStop();
            hints.SetToolTip(emergencyStopButton,"Dừng cả xe tự động, thủ công và phục hồi. Không cần chờ một lệnh vận hành khác kết thúc.");
            hints.SetToolTip(emergencyResetButton,"Chỉ nhả khóa sau khi ROS xác nhận toàn đội đã dừng; bấm Chạy riêng để tiếp tục tự động.");
            FitSidebarWidths(operationsPanel);FitSidebarWidths(automaticOperationsPanel);RenderManualOperator();
        }
        private Button JogButton(string text,string name,string icon,double linear,double angular)
        {
            string caption=text.StartsWith("Quay ") ? text.Substring(5) : text;
            var button=MakeButton(caption,name,88);button.Dock=DockStyle.Fill;button.Margin=new Padding(1);button.TabStop=false;
            hints.SetToolTip(button,text+(angular==0 ? " · 0,08 m/s" : " tại chỗ · 0,4 rad/s")+"; nhả để dừng.");
            button.Image=UiIcons.Create(icon,Color.FromArgb(0,106,181),14);button.TextImageRelation=TextImageRelation.ImageBeforeText;
            button.Font=new Font(Font.FontFamily,8.0f);
            button.MouseDown+=async(s,e)=>{if(e.Button==MouseButtons.Left)await BeginManualJog(button,linear,angular);};
            button.MouseUp+=(s,e)=>StopManualJog();button.MouseLeave+=(s,e)=>{if(heldJogButton==button)StopManualJog();};
            button.MouseCaptureChanged+=(s,e)=>{if(heldJogButton==button && !button.Capture)StopManualJog();};
            jogButtons.Add(button);return button;
        }
        private string manualJogMessage,manualJogRobot;
        private static string ManualReasonText(string reason)
        {
            switch(reason)
            {
                case "manual_peer_blocked":return "Vướng robot khác";
                case "manual_peer_stale":return "Chờ dữ liệu robot khác";
                case "manual_static_blocked": case "manual_static_clearance":return "Vướng tường hoặc vật cản";
                case "outside_operating_area":return "Ngoài vùng hoạt động";
                case "traffic_settling":case "taking_over":case "navigation_busy":return "Chưa hoàn tất bàn giao";
                case "manual_command_stale":return "Mất nhịp lệnh điều khiển tay";
                case "emergency_stop":return "Đang dừng khẩn cấp";
                case "pose_stale":case "tf_stale":case "tf_unavailable":return "Chờ dữ liệu vị trí mới";
                default:return ReasonText(reason);
            }
        }
        private async Task BeginManualJog(Button button,double linear,double angular)
        {
            if(!button.Enabled || jogId!=null || controlClient==null)return;
            manualJogMessage=null;manualJogRobot=SelectedRobotId;
            jogId=Guid.NewGuid().ToString("N");jogRobot=SelectedRobotId;jogClient=controlClient;
            jogLinear=linear;jogAngular=angular;heldJogButton=button;button.Capture=true;
            jogTimer.Start();await SendJogPulse();
        }
        private async Task SendJogPulse()
        {
            if(jogId==null || jogSending)return;
            string id=jogId;var client=jogClient;
            if(closing || !ContainsFocus || SelectedRobotId!=jogRobot || operationTabs.SelectedTab!=manualOperationsTab ||
                mainTabs.SelectedTab!=monitorTab || client!=controlClient) {StopManualJog();return;}
            jogSending=true;
            try {await client.SendManualDriveAsync(id,jogLinear,jogAngular);}
            catch(Exception error) {if(jogId==id){StopManualJog();if(!closing)AddEvent("WARN","Điều khiển tay đã dừng: "+error.Message);}}
            finally {jogSending=false;}
        }
        private void StopManualJog() {_ = StopManualJogAsync();}
        private Task StopManualJogAsync()
        {
            if(jogTimer!=null)jogTimer.Stop();
            var client=jogClient;string id=jogId;var button=heldJogButton;
            jogId=null;jogRobot=null;jogClient=null;heldJogButton=null;
            if(button!=null)button.Capture=false;
            if(client==null || id==null)return Task.CompletedTask;
            return client.StopManualDriveAsync(id);
        }
        private void TickManualOperator()
        {
            RenderManualOperator();
            if(closing || controlClient==null || !controlClient.Snapshot.IsRunning || !controlClient.Snapshot.IsFresh)return;
            long now=Stopwatch.GetTimestamp();
            if(operatorPolling || operatorPollRobot==SelectedRobotId && operatorPollAt!=0 && (now-operatorPollAt)*1000.0/Stopwatch.Frequency<1000)return;
            operatorPollAt=now;operatorPollRobot=SelectedRobotId;operatorPolling=true;
            var client=controlClient;PollManualOperator(client);
        }
        private async void PollManualOperator(UdpControlClient client)
        {
            try {await client.GetOperatorStateAsync();}
            catch(Exception error) {if(!closing && client==controlClient)hints.SetToolTip(manualOwnerLabel,"Chưa đồng bộ quyền: "+error.Message);}
            finally {operatorPolling=false;if(!closing)RenderManualOperator();}
        }
        private void RenderManualOperator()
        {
            if(manualOwnerLabel==null || closing)return;
            var op=SelectedOperator;var state=controlClient==null ? null : controlClient.Snapshot;
            bool fresh=op!=null && op.IsFresh;
            bool mixedLayout=IsFactoryLayout || loadedLayout!=null && loadedLayout.LayoutId=="regular";
            ObserveFleetSafety(op);
            bool manual=SelectedRobotControlMode=="manual";
            bool goal=state!=null && (state.ActiveCommandId!=null || state.Owner!="none" && state.State!="idle");
            bool jog=fresh && manual && op.Owner=="self" && op.CanJog && !EmergencyStopHeld &&
                state!=null && state.IsFresh && !goal && !mutationInProgress && !operatorMutating;
            manualJogGroup.Visible=mixedLayout;
            foreach(var button in jogButtons)button.Enabled=mixedLayout && jog;
            if(jogId!=null && (!jog || jogRobot!=SelectedRobotId))StopManualJog();
            manualTakeoverButton.Visible=mixedLayout;
            manualOwnerLabel.Visible=mixedLayout;
            if(operationsPanel.Controls.GetChildIndex(manualTakeoverButton)!=0)operationsPanel.Controls.SetChildIndex(manualTakeoverButton,0);
            if(operationsPanel.Controls.GetChildIndex(manualOwnerLabel)!=1)operationsPanel.Controls.SetChildIndex(manualOwnerLabel,1);
            if(operationsPanel.Controls.GetChildIndex(manualJogGroup)!=2)operationsPanel.Controls.SetChildIndex(manualJogGroup,2);
            manualTakeoverButton.Text=manual && fresh && op.Owner=="self" ? "Trả về tự động · "+SelectedRobotId : "Tiếp quản · "+SelectedRobotId;
            bool automationFresh=IsFactoryLayout ? FactoryFresh : WarehouseFresh;
            manualTakeoverButton.Enabled=mixedLayout && automationFresh && fresh && state!=null && state.IsFresh && !operatorMutating && !warehouseMutating && !factoryMutating &&
                !EmergencyStopHeld && op.ControlMode!="taking_over" && op.Owner!="external" && (!manual || op.Owner!="self" || op.CanRelease);
            manualOwnerLabel.Text=!fresh ? "Chờ ROS xác nhận quyền · "+SelectedRobotId : op.ControlMode=="taking_over" ? "Đang dừng chặng để tiếp quản · "+SelectedRobotId :
                manual ? (op.Owner=="self" ? "Thủ công · "+SelectedRobotId+" · giữ hàng và nhiệm vụ" : "Thủ công · đang do client khác giữ quyền") : "Tự động · "+SelectedRobotId;
            if(manual && manualJogRobot==SelectedRobotId && manualJogMessage!=null)manualOwnerLabel.Text="Bị chặn: "+manualJogMessage;
            else if(manual && fresh && op.Reason!=null && (op.Reason.StartsWith("manual_") && op.Reason!="manual_hold" || op.Reason.StartsWith("tf_") || op.Reason=="outside_operating_area"))
                manualOwnerLabel.Text="Bị chặn: "+ManualReasonText(op.Reason);
            manualOwnerLabel.ForeColor=fresh ? (manual ? Color.FromArgb(0,106,181) : HealthyColor) : WarningColor;
            bool connected=state!=null && state.IsRunning;
            var safety=fleetSafetyState;
            bool safetyFresh=safety!=null && (Stopwatch.GetTimestamp()-safety.ReceivedAtTicks)*1000.0/Stopwatch.Frequency<2500;
            bool selectedSafetyCurrent=fresh && safetyFresh && op.ControlEpoch==safety.ControlEpoch && op.Revision>=safety.Revision;
            emergencyStopButton.Enabled=mixedLayout && connected && !emergencySending;
            emergencyResetButton.Visible=EmergencyStopHeld;
            emergencyResetButton.Enabled=selectedSafetyCurrent && safety.EmergencyStop && safety.CanReset && !emergencySending && !emergencyResetSending && !emergencyRequestPending;
            emergencyStateLabel.Text=emergencyRequestPending ? "Đã yêu cầu dừng — chờ ROS xác nhận" : !safetyFresh ? (EmergencyStopHeld ? "Đã yêu cầu dừng — chờ ROS xác nhận" : "Dừng toàn đội: chờ xác nhận ROS") :
                safety.EmergencyStop ? (safety.AllStopped ? "ĐÃ DỪNG TOÀN ĐỘI · "+safety.StoppedCount+"/"+safety.TotalRobots : "ĐANG DỪNG · "+safety.StoppedCount+"/"+safety.TotalRobots+" robot") : "Dừng khẩn: đã nhả khóa";
            emergencyStateLabel.ForeColor=EmergencyStopHeld ? Color.Firebrick : Color.DimGray;
            emergencyStopButton.AccessibleDescription=emergencyStateLabel.Text;
            if(autoStartButton.Parent!=null)autoStartButton.Parent.Visible=!EmergencyStopHeld;
            hints.SetToolTip(manualOwnerLabel,manualOwnerLabel.Text+(op==null ? "" : " · "+op.Reason));
            if(EmergencyStopHeld){autoStartButton.Enabled=false;autoPauseButton.Enabled=false;autoCancelButton.Enabled=false;}
        }
        private async Task ToggleSelectedManual()
        {
            if(operatorMutating || controlClient==null)return;
            var op=SelectedOperator;if(op==null || !op.IsFresh)return;
            var client=controlClient;string robot=SelectedRobotId;
            operatorMutating=true;
            try {
                await StopManualJogAsync();
                if(client!=controlClient || robot!=SelectedRobotId)return;
                string action=op.ControlMode=="manual" && op.Owner=="self" ? "manual_release" : "manual_takeover";
                await SendWarehouseAction(action);operatorPollAt=0;
            }
            finally {operatorMutating=false;if(!closing)RenderManualOperator();}
        }
        private async Task StopAllRobots()
        {
            if(emergencySending || controlClient==null)return;
            StopManualJog();emergencySending=true;emergencyRequestPending=true;pendingFleetStopId=Guid.NewGuid().ToString("N");RenderManualOperator();
            try {await controlClient.StopFleetAsync(pendingFleetStopId);operatorPollAt=0;if(!closing)AddEvent("WARN","Đã gửi dừng khẩn toàn đội; đang xác nhận trạng thái thực.");}
            catch(Exception error){if(!closing)AddEvent("ERROR","Dừng toàn đội chưa xác nhận: "+error.Message);}
            finally {emergencySending=false;if(!closing)RenderManualOperator();}
        }
        private async Task ResetAllRobotsStop()
        {
            var op=SelectedOperator;var safety=fleetSafetyState;
            if(emergencySending || emergencyResetSending || controlClient==null || op==null || !op.IsFresh || !op.CanReset ||
                safety==null || op.ControlEpoch!=safety.ControlEpoch || op.Revision<safety.Revision || op.StopId!=safety.StopId)return;
            emergencyResetSending=true;RenderManualOperator();
            try {await controlClient.ResetFleetStopAsync(op.StopId);operatorPollAt=0;if(!closing)AddEvent("INFO","Đã yêu cầu nhả dừng. Đội vẫn chờ thao tác Chạy.");}
            catch(Exception error){if(!closing)AddEvent("WARN","Chưa nhả dừng: "+error.Message);}
            finally {emergencyResetSending=false;if(!closing)RenderManualOperator();}
        }
        #endregion

        #region Khối C · Chọn robot và cập nhật các lớp bản đồ của cả đội
        private Label trafficStatusLabel;
        // Dictionary tra theo robot_id để mẫu/vệt và độ mới của các robot không ghi đè lẫn nhau.
        private readonly Dictionary<string, string> fleetSamples = new Dictionary<string, string>();
        private readonly Dictionary<string, bool> fleetFresh = new Dictionary<string, bool>();

        // Tạo bảng tổng quan lúc khởi động; nhấn đúp một hàng chuyển robot điều khiển đang chọn.
        private void InitializeFleetOverview()
        {
            trafficStatusLabel = MakeLabel("Giao thông: chưa có dữ liệu điều phối", "trafficStatusLabel");
            trafficStatusLabel.Size = new Size(281, 30); trafficStatusLabel.ForeColor = Color.DimGray;
            var operations = operationReasonLabel.Parent;
            int index = operations.Controls.GetChildIndex(operationReasonLabel);
            operations.Controls.Add(trafficStatusLabel); operations.Controls.SetChildIndex(trafficStatusLabel, index + 1);
        }
        // Vẽ các robot từ snapshot độc lập; tuổi dữ liệu của một xe không làm mất dữ liệu của xe khác.

        // Đọc ảnh chụp từng kênh rồi cập nhật các lớp map cả đội trên luồng UI.
        private void RenderFleet()
        {
            if (closing || fleetClient == null || !fleetClient.IsRunning) return;
            foreach (var connection in fleetClient.Connections)
            {
                string id = connection.RobotId;
                var telemetry = connection.Telemetry.Telemetry;
                var packet = telemetry.Packet;
                var control = connection.Control == null ? null : connection.Control.Snapshot;
                bool fresh = control != null && control.IsFresh, wasFresh;
                if (fleetFresh.TryGetValue(id, out wasFresh) && wasFresh && !fresh) MarkUnresolved("connection_stale", id);
                fleetFresh[id] = fresh;
                // Khóa mẫu gồm phiên socket, phiên bridge và seq; cùng mẫu chỉ vẽ lại, không thêm vệt.
                string key = packet == null ? null : telemetry.SessionId + ":" + packet.BridgeId + ":" + packet.Sequence;
                string previous; fleetSamples.TryGetValue(id, out previous);
                bool poseFresh = packet != null && SourceFresh(telemetry, packet.Pose.State, packet.Pose.AgeMilliseconds);
                bool layoutMatch = !layoutProfilesEnabled || (control != null && control.LayoutMatches);
                mapControl.SetRobotPose(id, packet == null || !layoutMatch ? null : packet.Pose.X, packet == null || !layoutMatch ? null : packet.Pose.Y,
                    packet == null || !layoutMatch ? null : packet.Pose.Yaw, poseFresh, packet == null ? null : packet.BridgeId, key != previous);
                fleetSamples[id] = key;
                // Có chuyến active vẫn có thể đang chờ vùng giao thông, chưa chắc robot đang chạy.
                bool active = control != null && (control.ActiveCommandId != null || control.State == "executing" || control.State == "accepted" || control.State == "canceling");
                mapControl.SetRobotNavigation(id, active && layoutMatch ? control.Target : null, fresh && layoutMatch,
                    control == null || !layoutMatch ? null : control.Path,
                    fresh && layoutMatch ? control.PathDisplayState : "unconfirmed");
                mapControl.SetRobotTraffic(id, control == null || !layoutMatch ? null : control.Traffic);
            }
        }
        // Trạng thái điều phối được ROS quyết định; SCADA chỉ dịch thành thông tin cho người vận hành.
        private static string TrafficText(Models.TrafficSnapshot traffic)
        {
            if (traffic == null || !traffic.Available) return "Chưa có dữ liệu điều phối";
            if (!traffic.IsFresh) return "Dữ liệu điều phối cũ — chưa xác minh";
            if (!traffic.Enabled) return "Điều phối chưa bật";
            string text = traffic.State == "idle" ? "Không có chuyến" : traffic.State == "queued" ? "Đang chờ quyền" :
                traffic.State == "moving" ? "Được phép di chuyển" : traffic.State == "blocked" ? "Đang bị chặn" : "Chưa xác định";
            if (!String.IsNullOrEmpty(traffic.WaitingFor)) text += " · vùng " + traffic.WaitingFor;
            if (!String.IsNullOrEmpty(traffic.BlockingRobot)) text += " · chờ " + traffic.BlockingRobot;
            if (traffic.WaitMilliseconds > 0) text += " · " + (traffic.WaitMilliseconds / 1000).ToString("0.0") + " s";
            if (!String.IsNullOrEmpty(traffic.Reason)) text += " · " + TrafficReasonText(traffic.Reason);
            return text;
        }
        // Mã lý do giữ ổn định trong gói JSON, còn chuỗi tiếng Việt chỉ phục vụ hiển thị.
        private static string TrafficReasonText(string reason)
        {
            switch (reason)
            {
                // Các mã ROS mô tả chặng thoát biên riêng; đích của chuyến vẫn giữ nguyên.
                case "padding_escape": return "Đang đi chậm ra khỏi biên đệm vật cản";
                case "padding_escape_waiting": return "Chờ quyền cho đoạn thoát biên đệm";
                case "padding_escape_stopping": return "Đã ra khỏi biên đệm, đang chờ robot dừng";
                case "padding_escape_replanning": return "Đang tìm lại đường tới đích gốc sau khi thoát biên";
                case "padding_escape_unavailable": return "Không có đoạn thoát biên an toàn — cần người vận hành";
                case "padding_escape_timeout": return "Thoát biên quá thời hạn — đã yêu cầu robot dừng";
                case "start_static_blocked": return "Vị trí bắt đầu không đủ khoảng hở với vật cản tĩnh";
                case "stopping_for_replan": case "waiting_for_stop": return "Đang xác nhận robot dừng trước khi tìm đường lại";
                case "passing_right": return "Đang tránh về bên phải để vượt robot đối diện";
                case "yielding": return "Đang nhường đường rồi tiếp tục đích ban đầu";
                case "replanning": return "Đang tìm đường thay thế";
                case "planning_route": return "Đang lập đường Nav2 tới đích";
                case "waiting_for_corridor": return "Chờ robot đối diện ra khỏi hành lang hẹp";
                case "no_safe_recovery": return "Chưa có đường nhường an toàn — cần người vận hành";
                case "waiting_for_region": case "region_busy": case "waiting_for_reservation": return "Vùng đang được robot khác sử dụng";
                case "pose_stale": case "pose_unavailable": case "peer_pose_stale": return "Vị trí robot chưa được xác minh";
                case "region_occupied": return "Vùng đang có robot";
                case "stopping": return "Đang chờ robot dừng";
                case "path_outside_reservation": return "Đường Nav2 ra ngoài vùng đã được cấp quyền";
                case "nav2_failed": return "Nav2 không hoàn thành chuyến";
                case "unknown_goal": return "Chưa xác minh goal đang chạy";
                case "coordinator_reset": return "Điều phối vừa khởi động lại; đang xác minh";
                case "ready": return "Tuyến đã sẵn sàng";
                case "traffic_disabled": return "Điều phối chưa bật";
                case "route_blocked": return "Tuyến chưa thông";
                case "deadlock": case "deadlock_requires_operator": return "Phát hiện bế tắc — cần người vận hành";
                case "stale_fleet": return "Dữ liệu vị trí đội robot chưa mới";
                case "route_occupied": return "Tuyến đang được robot khác sử dụng";
                case "waiting_too_long": return "Đã chờ quá thời hạn";
                default: return reason;
            }
        }
        #endregion

    }

}
