// 01 · Khởi động và kết nối
// Điểm nối các phần của Form1: tạo giao diện, nạp cấu hình, gắn sự kiện UDP và lên lịch cập nhật. Đọc sau Program.cs.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Drawing;
using System.Windows.Forms;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Threading.Tasks;
using SCADA_AMR.Models;
using SCADA_AMR.Networking;
using SCADA_AMR.Services;
using System.Linq;

namespace SCADA_AMR
{
    // Form1 ghép dữ liệu đường truyền, telemetry và bản đồ trên luồng giao diện WinForms.
    // partial cho phép chia cùng lớp Form1 thành nhiều file: giám sát, điều khiển và toàn đội.
    // Form1.Designer.cs bố trí khung; Form1.Monitoring.cs gom thẻ, chi tiết, pin và trend.
    // Trong file này: đọc Khối A để hiểu vòng đời Form, rồi Khối B kết nối và Khối C đồng bộ mặt bằng.
    public partial class Form1 : Form
    {
        #region Khối B · Hộp kết nối gateway UDP
        private Form connectionDialog;
        private Label connectionStatusLabel;
        private void BuildConnectionSettings()
        {
            // Cửa sổ nhỏ thay cho tab thử UDP; không còn chế độ PING/PONG.
            connectionDialog=new Form{Name="connectionSettingsDialog",Text="Kết nối ROS",StartPosition=FormStartPosition.CenterParent,
                FormBorderStyle=FormBorderStyle.FixedDialog,MinimizeBox=false,MaximizeBox=false,ShowInTaskbar=false,ClientSize=new Size(530,260),Font=Font};
            var grid=new TableLayoutPanel{Dock=DockStyle.Fill,Padding=new Padding(18),ColumnCount=2,RowCount=5};
            grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,115));grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            for(int i=0;i<4;i++)grid.RowStyles.Add(new RowStyle(SizeType.Absolute,i==3 ? 54 : 38));grid.RowStyles.Add(new RowStyle(SizeType.Percent,100));
            serverIpTextBox=new TextBox{Name="serverIpTextBox",Text="172.25.78.127",Dock=DockStyle.Fill};
            serverPortNumeric=new NumericUpDown{Name="serverPortNumeric",Minimum=1,Maximum=65535,Value=15000,Dock=DockStyle.Fill};
            grid.Controls.Add(new Label{Text="IP ROS",AutoSize=true},0,0);grid.Controls.Add(serverIpTextBox,1,0);
            grid.Controls.Add(new Label{Text="Cổng UDP",AutoSize=true},0,1);grid.Controls.Add(serverPortNumeric,1,1);
            connectionStatusLabel=new Label{Name="connectionStatusLabel",Text="Chưa kết nối ROS",Dock=DockStyle.Fill,AutoEllipsis=true};grid.Controls.Add(connectionStatusLabel,0,2);grid.SetColumnSpan(connectionStatusLabel,2);
            var buttons=new FlowLayoutPanel{Dock=DockStyle.Fill};startButton=MakeButton("Kết nối","startButton",135);stopButton=MakeButton("Ngắt kết nối","stopButton",150);stopButton.Enabled=false;
            buttons.Controls.AddRange(new Control[]{startButton,stopButton});grid.Controls.Add(buttons,0,3);grid.SetColumnSpan(buttons,2);
            var help=new Label{Text="Telemetry 1 Hz · dữ liệu quá 2 giây sẽ được đánh dấu cũ.\nNgắt kết nối SCADA không hủy chuyến đã nhận ở ROS.",Dock=DockStyle.Fill,ForeColor=Color.SlateGray};grid.Controls.Add(help,0,4);grid.SetColumnSpan(help,2);
            connectionDialog.Controls.Add(grid);
            connectionDialog.FormClosing+=(s,e)=>{if(e.CloseReason==CloseReason.UserClosing){e.Cancel=true;connectionDialog.Hide();}};
        }
        private void OpenConnectionSettings()
        {RenderSnapshot(udpClient.Snapshot);connectionDialog.ShowDialog(this);}
        #endregion

        #region Khối A · Khởi tạo Form, cập nhật dữ liệu và đóng tài nguyên
        private UdpTestClient udpClient = new UdpTestClient();
        // fleetClient giữ kênh của mọi robot; udpClient bên trên trỏ tới robot đang được chọn.
        private UdpFleetClient fleetClient;
        // Lưu trạng thái đã hiển thị để chỉ phát sự kiện khi trạng thái ROS/đường truyền thay đổi.
        private readonly Dictionary<string, string> observedStates = new Dictionary<string, string>();
        private WarehouseMap warehouseMap;
        private bool closing, resourcesDisposed, allowClose;
        // Revision loại bỏ bản cập nhật cũ; SessionId tách các lần mở kết nối UDP.
        // Các mốc Stopwatch đo độ mới theo thời gian thực, kể cả khi Gazebo tạm dừng /clock.
        private long displayedRevision = -1, clientSession = -1, sessionStartedAt;
        private string displayedTelemetryKey;
        private long dataViewAt;
        private static readonly Color HealthyColor = Color.FromArgb(0, 118, 90);
        private static readonly Color WarningColor = Color.FromArgb(173, 96, 0);
        private static readonly Color MissingColor = Color.FromArgb(122, 132, 143);
        // Tạo cửa sổ: dựng các vùng UI trước, sau đó gắn sự kiện và bắt đầu nhịp cập nhật.

        public Form1() : this(null, null) { }
        // Tạo cửa sổ: dựng các vùng UI trước, sau đó gắn sự kiện và bắt đầu nhịp cập nhật.
        // Nạp bản đồ mô phỏng, đăng ký sự kiện UDP rồi khởi tạo màn hình khi chưa có dữ liệu.
        // Lỗi nạp map được hiển thị; timer vẫn cập nhật trạng thái và độ mới của dữ liệu.
        public Form1(string operatorDirectory, string mapPath)
        {
            InitializeComponent();
            try
            {
                // Bản đồ YAML/PGM xác định kích thước, độ phân giải và phép đổi pixel sang mét ROS.
                // WarehouseMapControl nạp thêm mặt bằng vector khớp bản đồ để vẽ kệ, tường và các khu vực.
                warehouseMap = WarehouseMap.Load(mapPath ?? Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "Assets", "Map", "Profiles", "factory", "warehouse_map.yaml"));
                mapControl.Map = warehouseMap;
                AddEvent("INFO", "Đã nạp mặt bằng 2D và bản đồ kiểm tra ô đích: " + warehouseMap.Width + " × " + warehouseMap.Height + " pixel, " + warehouseMap.Resolution.ToString("0.###", CultureInfo.InvariantCulture) + " m/pixel.");
            }
            catch (Exception error)
            {
                if (warehouseMap != null) { warehouseMap.Dispose(); warehouseMap = null; }
                mapControl.EmptyMessage = "Không nạp được mặt bằng kho.\n" + error.Message;
                AddEvent("ERROR", "Bản đồ: " + error.Message);
            }
            RenderSnapshot(udpClient.Snapshot);
            RenderTelemetry(udpClient.Telemetry);
            InitializeControl(operatorDirectory);
            InitializeAnalytics();
            InitializeReports();
            InitializeWaitViews();
            InitializeLayouts(mapPath == null);
            InitializeWarehouse();
            InitializeFactory();
            InitializeManualOperator();
            AddEvent("INFO", "SCADA sẵn sàng.");
            AddLog("INFO", "Đội robot · UDP JSON · timeout 2000 ms. Telemetry, đường đi, vùng quyền 1 Hz; quyền điều khiển 2 Hz.");
            // Timer của WinForms chạy trên luồng giao diện; nó chỉ cập nhật màn hình theo snapshot.
            freshnessTimer.Start();
        }

        // Mở phiên giám sát cho robot được chọn; chế độ monitor mở thêm client điều khiển v2.
        // Ngắt vệt cũ để không nối vị trí robot của hai phiên mạng thành một hành trình.
        private void startButton_Click(object sender, EventArgs e)
        {
            StopManualJog();
            try
            {
                mapControl.BreakTrail();
                fleetClient.Start(serverIpTextBox.Text.Trim(), Decimal.ToInt32(serverPortNumeric.Value), true);
                RestoreTrackedTrips();
                RenderSnapshot(udpClient.Snapshot); RenderTelemetry(udpClient.Telemetry);
                RenderControl();
            }
            catch (Exception error)
            {
                fleetClient.Stop(); ResetDisconnectedView();
                AddLog("ERROR", error.Message);
                MessageBox.Show(this, error.Message, "Không mở được UDP", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }
        // Ngắt kết nối chỉ dừng phía SCADA. Goal Nav2 đã nhận vẫn có thể tiếp tục trong mô phỏng;
        // kết quả chưa xác nhận được đánh dấu chưa rõ thay vì suy ra robot đã hủy hoặc dừng.
        private void stopButton_Click(object sender, EventArgs e)
        {
            StopManualJog();
            MarkUnresolved("disconnected");
            fleetClient.Stop();
            ResetDisconnectedView();
        }
        // Ngắt kết nối là trạng thái chưa có dữ liệu, khác với mất phản hồi khi socket vẫn mở.
        // Chỉ bỏ cache trực tiếp; lịch sử chuyến, cảnh báo và các điểm đích đã lưu vẫn giữ nguyên.
        private void ResetDisconnectedView()
        {
            selectedRobot="robot_1";
            var first=fleetClient.GetRobot(selectedRobot);udpClient=first.Telemetry;controlClient=first.Control;
            mapControl.RobotId=selectedRobot;
            displayedRevision=-1;clientSession=-1;displayedTelemetryKey=null;dataViewAt=0;
            fleetSamples.Clear();fleetFresh.Clear();observedStates.Clear();restoredSessions.Clear();
            operatorPollAt=0;operatorPollRobot=null;manualJogMessage=null;manualJogRobot=null;
            fleetSafetyState=null;retiredControlEpochs.Clear();emergencyKnownStopped=false;
            emergencyRequestPending=false;pendingFleetStopId=null;
            ResetFactoryView();ResetWarehouseView();ResetAnalytics();factoryPollAt=warehousePollAt=0;
            trendHistory.Clear();trendPaused=false;frozenTrends=null;frozenBatteryTrends=null;frozenAt=0;
            pauseTrend.Text="Tạm dừng xem";
            mapControl.ResetLayoutLayers();SetMapGoalSelection(false);ClearPreview();mapControl.FitMap();
            SyncLayout();RefreshDestinations();ShowRobotOverview();
            RenderSnapshot(udpClient.Snapshot);RenderTelemetry(udpClient.Telemetry);
            RenderControl();RenderFactory();RenderTrends();
            AddEvent("INFO","Đã ngắt kết nối ROS; SCADA trở về chế độ xem trước.");
        }
        // Callback mạng chuyển về UI rồi kiểm tra revision và phiên, bỏ bản tin đến trễ của phiên cũ.
        private void ClientUpdated(object sender, UdpClientUpdateEventArgs e)
        {
            OnUi(() =>
            {
                if (!ReferenceEquals(sender, udpClient) || e.Snapshot.Revision < displayedRevision || e.Snapshot.SessionId != udpClient.Snapshot.SessionId) return;
                RenderSnapshot(e.Snapshot); AddLog(e.Direction, e.Message);
            });
        }
        // Chỉ nhận mẫu thuộc phiên đang chạy. Khi vẽ, lấy snapshot hiện tại để UI không lùi về mẫu cũ
        // nếu nhiều callback UDP đang chờ xử lý trên luồng giao diện.
        private void ClientTelemetryReceived(object sender, TelemetryReceivedEventArgs e)
        {
            if (closing || e.Snapshot.SessionId != udpClient.Snapshot.SessionId || !udpClient.Snapshot.IsRunning) return;
            // Timer UI đọc ảnh chụp hiện tại; không tích lũy callback vẽ cho các mẫu đã cũ.
        }
        // WinForms chỉ cho phép cập nhật control từ luồng UI; BeginInvoke xếp tác vụ mạng vào luồng đó.
        // Kiểm tra trạng thái đóng trước và sau khi xếp hàng để tránh cập nhật form đã được hủy.
        private void OnUi(Action action)
        {
            if (closing || IsDisposed || !IsHandleCreated) return;
            if (InvokeRequired)
            {
                try { BeginInvoke(new Action(() => { if (!closing && !IsDisposed) action(); })); }
                catch (InvalidOperationException) { }
            }
            else action();
        }
        // Mở socket chưa chứng minh ROS còn phản hồi; telemetry hợp lệ mới xác nhận liên lạc.
        private void RenderSnapshot(ClientSnapshot state)
        {
            if (closing || state.Revision < displayedRevision) return;
            displayedRevision = state.Revision;
            if (clientSession != state.SessionId)
            {
                clientSession = state.SessionId;
                sessionStartedAt = Stopwatch.GetTimestamp(); displayedTelemetryKey = null; mapControl.BreakTrail();
            }
            bool running = fleetClient == null ? state.IsRunning : fleetClient.IsRunning;
            startButton.Enabled = !running; stopButton.Enabled = running;
            serverIpTextBox.Enabled = serverPortNumeric.Enabled = !running;
            connectionStatusLabel.Text = running ? "Đang nhận dữ liệu · ROS " + serverIpTextBox.Text.Trim() + ":" + serverPortNumeric.Value : "Chưa kết nối ROS";
        }
        // Mốc chưa được ghi có tuổi vô hạn; Stopwatch là đồng hồ đơn điệu, độc lập giờ hệ thống và /clock.
        private static double Elapsed(long timestamp) { return timestamp == 0 ? Double.PositiveInfinity : (Stopwatch.GetTimestamp() - timestamp) * 1000.0 / Stopwatch.Frequency; }
        // Một gói UDP mới vẫn có thể chứa pose/odom cũ. Độ mới nguồn tính bằng tuổi tại bridge
        // cộng thời gian đã trôi qua kể từ khi Windows nhận gói; tổng phải không quá 2.000 ms.
        private static bool SourceFresh(TelemetrySnapshot snapshot, string state, long? sourceAge)
        {
            return snapshot.IsFresh && state == "fresh" && sourceAge.HasValue && snapshot.AgeMilliseconds.HasValue &&
                sourceAge.Value + snapshot.AgeMilliseconds.Value <= 2000;
        }
        // Giá trị chưa có hiển thị dấu gạch; multiplier phục vụ đổi yaw từ radian ROS sang độ trên UI.
        private static string ValueText(double? value, string format, string unit, double multiplier = 1)
        {
            return value.HasValue ? (value.Value * multiplier).ToString(format, CultureInfo.CurrentCulture) + " " + unit : "—";
        }
        private static void SetValue(Label label, string text, bool fresh) { label.Text = text; label.ForeColor = fresh ? Color.FromArgb(29, 56, 82) : MissingColor; }
        // Tách độ mới của đường truyền, gói telemetry và từng nguồn pose/vận tốc.
        // Độ mới kênh telemetry và các nguồn ROS được kiểm tra độc lập.
        private void RenderTelemetry(TelemetrySnapshot snapshot)
        {
            if (closing) return;
            ClientSnapshot client = udpClient.Snapshot;
            var packet = snapshot == null ? null : snapshot.Packet;
            RenderBattery(snapshot);
            bool transportFresh = snapshot != null && snapshot.IsFresh;
            // Telemetry hợp lệ trong cửa sổ 2 giây xác nhận kênh của robot đang chọn.
            // Phiên mới có thời gian chờ ban đầu trước khi hiện cảnh báo quá hạn.
            bool linkFresh = client.IsRunning && transportFresh;
            string linkState = !client.IsRunning ? "stopped" : linkFresh ? "fresh" : Elapsed(sessionStartedAt) <= 2000 ? "waiting" : "stale";
            linkValueLabel.Text = !client.IsRunning ? "Chưa kết nối" : linkFresh ? "Có phản hồi" : linkState == "waiting" ? "Đang chờ phản hồi" : "Quá hạn phản hồi";
            linkValueLabel.ForeColor = linkFresh ? HealthyColor : linkState == "stale" ? WarningColor : MissingColor;
            Observe("link", linkState, "Liên lạc UDP: " + linkValueLabel.Text, linkState == "stale" ? "WARN" : "INFO", snapshot);
            string telemetryState = !client.IsRunning ? "stopped" : transportFresh ? "fresh" : packet == null ? "missing" : "stale";
            telemetryValueLabel.Text = telemetryState == "fresh" ? "Đang cập nhật · " + snapshot.AgeMilliseconds.Value.ToString("0") + " ms"
                : packet == null ? "Chưa có dữ liệu" : "Dữ liệu cũ · " + (snapshot.AgeMilliseconds.GetValueOrDefault() / 1000).ToString("0.0") + " s";
            telemetryValueLabel.ForeColor = transportFresh ? HealthyColor : packet == null ? MissingColor : WarningColor;
            Observe("telemetry", telemetryState, "Dữ liệu giám sát: " + (transportFresh ? "đã nhận dữ liệu mới" : telemetryValueLabel.Text), telemetryState == "stale" ? "WARN" : "INFO", snapshot);
            // Pose map và vận tốc odom có tuổi nguồn riêng; nguồn stale/missing không được hiển thị là hợp lệ
            // chỉ vì bridge vẫn trả lời yêu cầu UDP.
            bool poseFresh = packet != null && SourceFresh(snapshot, packet.Pose.State, packet.Pose.AgeMilliseconds);
            bool velocityFresh = packet != null && SourceFresh(snapshot, packet.Velocity.State, packet.Velocity.AgeMilliseconds);
            string poseState = packet == null || packet.Pose.State == "missing" ? "missing" : poseFresh ? "fresh" : "stale";
            poseStatusLabel.Text = poseState == "fresh" ? "Vị trí hợp lệ" : poseState == "missing" ? "Chưa có vị trí" : "Vị trí đã cũ";
            poseStatusLabel.ForeColor = poseFresh ? HealthyColor : poseState == "stale" ? WarningColor : MissingColor;
            Observe("pose", poseState, "Vị trí robot: " + poseStatusLabel.Text, poseState == "stale" ? "WARN" : "INFO", snapshot);
            string velocityState = packet == null || packet.Velocity.State == "missing" ? "missing" : velocityFresh ? "fresh" : "stale";
            Observe("velocity", velocityState, "Vận tốc: " + (velocityFresh ? "dữ liệu hợp lệ" : velocityState == "missing" ? "chưa có dữ liệu" : "dữ liệu đã cũ"), velocityState == "stale" ? "WARN" : "INFO", snapshot);
            // Nav2 readiness chỉ đáng tin khi telemetry còn mới; thiếu dữ liệu dùng trạng thái chưa xác minh.
            bool? ready = transportFresh && packet != null ? packet.Navigation.Ready : null;
            navReadyLabel.Text = !ready.HasValue ? "Chưa xác minh" : ready.Value ? "Sẵn sàng" : "Chưa sẵn sàng";
            navReadyLabel.ForeColor = ready == true ? HealthyColor : ready == false ? WarningColor : MissingColor;
            SetValue(detailNavReady,navReadyLabel.Text,ready==true);
            Observe("nav_ready", ready.HasValue ? ready.Value.ToString() : "unknown", "Nav2: " + navReadyLabel.Text, ready == false ? "WARN" : "INFO", snapshot);
            SetValue(xValueLabel, ValueText(packet == null ? null : packet.Pose.X, "0.000", "m"), poseFresh);
            SetValue(yValueLabel, ValueText(packet == null ? null : packet.Pose.Y, "0.000", "m"), poseFresh);
            SetValue(yawValueLabel, ValueText(packet == null ? null : packet.Pose.Yaw, "0.0", "°", 180.0 / Math.PI), poseFresh);
            linearGauge.SetReading(packet == null ? null : packet.Velocity.Linear, velocityFresh);
            angularGauge.SetReading(packet == null ? null : packet.Velocity.Angular, velocityFresh);
            string motion = "—";
            // Phân loại đứng yên/di chuyển/quay từ ngưỡng vận tốc khi odom còn mới.
            // Đây là thông tin hiển thị; quyền gửi lệnh vẫn do trạng thái điều khiển từ bridge quyết định.
            if (velocityFresh)
            {
                double v = Math.Abs(packet.Velocity.Linear.Value), w = Math.Abs(packet.Velocity.Angular.Value);
                motion = v >= 0.01 ? "Đang di chuyển" : w >= 0.02 ? "Đang quay" : "Đứng yên";
            }
            SetValue(movementValueLabel, motion, velocityFresh);
            string navState = packet == null ? "unknown" : packet.Navigation.State;
            if (ready == false) navState = "unknown";
            SetValue(navStateLabel, NavigationText(navState) + (packet != null && !transportFresh ? " (cũ)" : ""), transportFresh);
            string goalId = packet == null ? null : packet.Navigation.GoalId;
            SetValue(goalValueLabel, String.IsNullOrEmpty(goalId) ? "—" : goalId.Substring(0, 16) + "\n" + goalId.Substring(16), transportFresh);
            if (transportFresh) Observe("navigation", navState + ":" + goalId, "Điều hướng: " + NavigationText(navState) + (String.IsNullOrEmpty(goalId) ? "" : " · goal " + goalId), navState == "aborted" ? "WARN" : "INFO", snapshot);
            // Thời gian mô phỏng lấy từ /clock. not_advancing giúp nhận biết Gazebo đang pause
            // hoặc clock chưa tiến dù kết nối UDP vẫn hoạt động.
            string clock = packet == null ? "—" : ValueText(packet.SimTimeSeconds, "0.0", "s");
            if (packet != null) clock += "\n" + (packet.ClockState == "running" ? "Clock đang tiến" : packet.ClockState == "not_advancing" ? "Clock chưa tiến" : "Chưa nhận /clock");
            SetValue(clockValueLabel, clock, transportFresh && packet != null && packet.ClockState == "running");
            if (transportFresh && packet != null)
                Observe("clock", packet.ClockState, packet.ClockState == "not_advancing" ? "Thời gian mô phỏng chưa tiến; kiểm tra Gazebo và /clock." : packet.ClockState == "running" ? "Thời gian mô phỏng đang tiến." : "Chưa nhận thời gian /clock.", packet.ClockState == "not_advancing" ? "WARN" : "INFO", snapshot);
            // Khóa mẫu gồm phiên client, phiên bridge và số thứ tự. Timer có thể vẽ lại cùng mẫu
            // để cập nhật tuổi dữ liệu nhưng chỉ mẫu mới mới được bổ sung vào vệt hành trình.
            string sampleKey = packet == null ? null : snapshot.SessionId + ":" + packet.BridgeId + ":" + packet.Sequence;
            bool newSample = sampleKey != displayedTelemetryKey;
            if (packet != null)
            {
                if (!layoutProfilesEnabled || (controlClient != null && controlClient.Snapshot.LayoutMatches))
                    mapControl.SetPose(packet.Pose.X, packet.Pose.Y, packet.Pose.Yaw, poseFresh, packet.BridgeId, newSample);
                else mapControl.SetPose(null, null, null, false, null, false);
            }
            else mapControl.SetPose(null, null, null, false, null, false);
            displayedTelemetryKey = sampleKey;
        }
        // Đổi trạng thái ROS/Nav2 thành nhãn tiếng Việt; trạng thái chưa nhận biết được giữ là chưa xác định.
        private static string NavigationText(string state)
        {
            switch (state)
            {
                case "idle": return "Chưa có goal";
                case "received": return "Đã nhận yêu cầu";
                case "initializing": return "Đang xác nhận pose";
                case "accepted": return "Đã nhận goal";
                case "executing": return "Đang thực hiện";
                case "canceling": return "Đang hủy";
                case "succeeded": return "Đã đến đích";
                case "canceled": return "Đã hủy";
                case "aborted": return "Thất bại";
                case "rejected": return "Bị từ chối";
                default: return "Chưa xác định";
            }
        }
        // Chỉ ghi nhận chuyển trạng thái, tránh tạo hàng loạt sự kiện giống nhau mỗi lần timer hoặc UDP cập nhật.
        private void Observe(string key, string value, string message, string level, TelemetrySnapshot snapshot)
        {
            key = SelectedRobotId + ":" + key;
            string previous;
            if (observedStates.TryGetValue(key, out previous) && previous == value) return;
            observedStates[key] = value; AddEvent(level, message);
        }
        // Timer vẫn tính lại độ mới khi không có gói mới, vì mất UDP không tạo callback nhận dữ liệu.
        // Nhờ đó UI chuyển sang stale và khóa thao tác theo trạng thái thực tế của kết nối.
        private void freshnessTimer_Tick(object sender, EventArgs e)
        {
            // Kiểm tra thao tác/độ mới mỗi 100 ms; bảng robot và pin chỉ vẽ 1 Hz.
            // Kéo/zoom và phản hồi thao tác vẫn xử lý ngay bằng các sự kiện UI.
            SyncLayout();
            TickWarehouse();
            TickFactory();
            TickManualOperator();
            TickAnalytics();
            TickWaitViews();
            RestoreTrackedTrips();
            if (dataViewAt == 0 || Elapsed(dataViewAt) >= ScadaRefreshRates.DataViewMilliseconds)
            {
                dataViewAt = Stopwatch.GetTimestamp();
                RenderSnapshot(udpClient.Snapshot); RenderTelemetry(udpClient.Telemetry);
                RenderFleet(); ObserveFleetReportEvents(); RefreshHistoryIfNeeded(); RenderDataDashboard(); RenderTrends();
            }
            RenderControl();
        }
        // Các thao tác xem bản đồ chỉ thay đổi camera/vệt hiển thị, không gửi goal hay thay đổi pose ROS.
        private void fitMapButton_Click(object sender, EventArgs e) { mapControl.FollowRobot=false; mapControl.FitMap(); }
        // Không dựng danh sách TX/RX. Chỉ chuyển lỗi đáng chú ý sang nhật ký cảnh báo.
        private void AddLog(string direction, string message)
        {
            if (closing || IsDisposed) return;
            if (direction == "ERROR" || direction == "TIMEOUT") AddEvent(direction, message);
        }
        private void AddEvent(string level, string message) { if(RoutineEventInfo(level,message))return; RecordReportEvent(level, message); lastEventLabel.Text = message; hints.SetToolTip(lastEventLabel, message); }
        private void AddRow(ListView list, string kind, string message)
        {
            if (closing || IsDisposed) return;
            var row = new ListViewItem(DateTime.Now.ToString("HH:mm:ss.fff")); row.SubItems.Add(kind); row.SubItems.Add(message);
            row.ForeColor = kind == "ERROR" || kind == "TIMEOUT" ? Color.Firebrick : kind == "WARN" ? WarningColor : kind == "RX" ? HealthyColor : ForeColor;
            list.BeginUpdate(); list.Items.Add(row); while (list.Items.Count > 500) list.Items.RemoveAt(0); list.EndUpdate(); row.EnsureVisible();
        }
        private void logListView_SizeChanged(object sender, EventArgs e)
        {
            var list = (ListView)sender;
            if (list.Columns.Count >= 3) list.Columns[2].Width = Math.Max(350, list.ClientSize.Width - 224);
        }
        private async void Form1_FormClosing(object sender, FormClosingEventArgs e)
        {
            if (allowClose) return;
            e.Cancel = true;
            if (closing) return;
            MarkUnresolved("application_closed");
            var manualStopped=StopManualJogAsync();
            AddEvent("INFO","Đóng phiên SCADA.");
            closing = true; Enabled = false; freshnessTimer.Stop();
            await manualStopped;
            fleetClient.Stop();
            // Hoàn tất báo cáo và lưu lịch sử Auto trước khi đóng form.
            try { await reportExportTask; } catch { }
            if(automaticHistory!=null)await automaticHistory.FlushCompletion;
            if(eventHistory!=null)await eventHistory.FlushCompletion;
            allowClose = true;
            if (!IsDisposed) BeginInvoke(new Action(Close));
        }
        // Ngừng timer, bỏ đăng ký sự kiện và đóng client để không cập nhật vào Form đã hủy.
        // Dừng timer, gỡ callback và giải phóng client/map khi form đóng; cờ resourcesDisposed
        // bảo đảm cleanup chỉ chạy một lần dù nhiều đường đóng form cùng gọi Dispose.
        private void DisposeMonitoring()
        {
            if (resourcesDisposed) return;
            resourcesDisposed = true; closing = true; CancelDraftValidation();
            StopManualJog();if(jogTimer!=null){jogTimer.Stop();jogTimer.Dispose();}
            if (freshnessTimer != null) freshnessTimer.Stop();
            if (fleetClient != null) fleetClient.Dispose(); else udpClient.Dispose();
            if(automaticHistory!=null)automaticHistory.Error-=ReportStoreError;
            // Dispose trực tiếp (không qua nút đóng) cũng hoàn tất ghi, không để worker giữ file.
            if(eventHistory!=null){eventHistory.Error-=EventHistoryError;eventHistory.FlushCompletion.GetAwaiter().GetResult();}
            if (connectionDialog != null) connectionDialog.Dispose();
            if (warehouseMap != null) warehouseMap.Dispose();
        }
        #endregion

        #region Khối C · Chọn và đồng bộ profile mặt bằng
        private ComboBox layoutSelector;
        private Label layoutStatus;
        private LayoutInfo loadedLayout;
        private bool layoutProfilesEnabled;

        private void InitializeLayouts(bool enabled)
        {
            layoutProfilesEnabled = enabled;
            layoutSelector = new ComboBox { Name = "layoutSelector", Dock=DockStyle.Fill,
                DropDownStyle = ComboBoxStyle.DropDownList, Margin = Padding.Empty };
            layoutSelector.Items.AddRange(new object[] { "Bố cục: tự động theo ROS", "Kho kệ đồng nhất", "Nhà máy nhiều công đoạn" });
            layoutSelector.SelectedIndex = 0;
            layoutStatus = new Label { Name = "layoutStatus", AutoSize = false, Dock=DockStyle.Fill,
                TextAlign = ContentAlignment.MiddleLeft, AutoEllipsis=true };
            mapSidebarTools.Controls.Add(layoutSelector,0,1);
            mapSidebarTools.Controls.Add(layoutStatus,0,3);
            layoutSelector.SelectedIndexChanged += (s, e) =>
            {
                if (!layoutProfilesEnabled || fleetClient.IsRunning) return;
                ApplyLayout(layoutSelector.SelectedIndex == 1 ? "regular" : "factory");
            };
            if (enabled) ApplyLayout("factory");
            else { layoutSelector.Enabled = false; layoutStatus.Text = "Map tùy chỉnh"; }
        }

        private void ApplyLayout(string id)
        {
            if (loadedLayout != null && loadedLayout.LayoutId == id) return;
            WarehouseMap candidate = null;
            try
            {
                LayoutInfo info;
                candidate = LayoutProfile.Open(id, out info);
                var previous = warehouseMap;
                mapControl.Map = candidate;
                warehouseMap = candidate; candidate = null;
                loadedLayout = info;
                mapControl.ResetLayoutLayers();
                ResetFactoryView();
                ResetWarehouseView();
                fleetClient.SetExpectedLayout(info);
                displayedTelemetryKey = null;
                ClearPreview();
                SeedChargingPoints();
                RefreshDestinations(); RefreshTrips();
                if (previous != null) previous.Dispose();
                AddEvent("INFO", "Đã nạp bố cục: " + info.Name);
            }
            catch (Exception error)
            {
                if (candidate != null) candidate.Dispose();
                layoutStatus.Text = "Không nạp được bố cục: " + error.Message;
                layoutStatus.ForeColor = Color.Firebrick;
                AddEvent("ERROR", layoutStatus.Text);
            }
        }

        private void SyncLayout()
        {
            if (!layoutProfilesEnabled || fleetClient == null) return;
            layoutSelector.Enabled = !fleetClient.IsRunning;
            if (!fleetClient.IsRunning && layoutSelector.SelectedIndex == 0) ApplyLayout("factory");
            var state = controlClient == null ? null : controlClient.Snapshot;
            var remote = state == null ? null : state.Layout;
            if (state != null && state.IsRunning && state.IsFresh && remote != null &&
                layoutSelector.SelectedIndex == 0 && remote.LayoutId != "current") ApplyLayout(remote.LayoutId);
            bool match = state != null && state.LayoutMatches && state.IsFresh;
            layoutStatus.ForeColor = match ? Color.DarkGreen : Color.DarkGoldenrod;
            layoutStatus.Text = !fleetClient.IsRunning ? (loadedLayout == null ? "Chưa nạp mặt bằng" : loadedLayout.Name + " · xem trước") :
                remote == null ? "Đang xác nhận bố cục ROS…" : remote.LayoutId == "current" ? "Bố cục ROS không còn trong danh sách hiển thị" : match ? remote.Name + " · đã đồng bộ" :
                "Bố cục chưa khớp/sẵn sàng · khóa gửi đích";
            hints.SetToolTip(layoutStatus, layoutStatus.Text);
            hints.SetToolTip(layoutSelector, "Đổi world ở ROS sau khi dừng nhiệm vụ. Mục này chọn mặt bằng xem trước; không đổi Gazebo.");
        }

        private void SeedChargingPoints()
        {
            if (loadedLayout != null && loadedLayout.LayoutId == "factory" && operatorStore.CanWrite)
            {
                string seed = Path.Combine(operatorStore.DirectoryPath,"factory-points-"+loadedLayout.Revision+".initialized");
                if (!File.Exists(seed))
                {
                    foreach(var f in mapControl.Floorplan.Features)
                        if(f.Role=="zone" && (f.Id.StartsWith("IN_") || f.Id.StartsWith("OUT_") || f.Id.StartsWith("Q") || f.Id.StartsWith("S")))
                            foreach(string robot in mapControl.Floorplan.Features.Where(p=>p.Role=="zone" && p.Id.StartsWith("S")).Select(p=>"robot_"+p.Id.Substring(1)))
                            {
                                var saved=operatorStore.GetDestinations(robot,MapIdentity).FirstOrDefault(p=>p.Name==f.Id);
                                // Chỉ di chuyển điểm sạc mặc định cũ; điểm người dùng tự chỉnh được giữ lại.
                                int number;bool oldDefault=saved!=null && f.Id.StartsWith("S") && Int32.TryParse(f.Id.Substring(1),out number)
                                    && Math.Abs(saved.X-(-9.5+.75*(number-1)))<.001
                                    && Math.Abs(saved.Y+7.35)<.001 && Math.Abs(saved.Yaw-Math.PI/2)<.001;
                                if(saved==null || oldDefault)
                                    operatorStore.SaveDestination(saved==null ? null : saved.Id,robot,MapIdentity,f.Id,new MapPose{X=f.X,Y=f.Y,Yaw=f.Id.StartsWith("Q") ? (f.Y>0 ? 0 : Math.PI) : Math.PI/2});
                            }
                    File.WriteAllText(seed,MapIdentity);
                }
                return;
            }
            if (loadedLayout == null || loadedLayout.LayoutId != "regular" || !operatorStore.CanWrite) return;
            string marker = Path.Combine(operatorStore.DirectoryPath, "regular-charging-points.initialized");
            if (File.Exists(marker)) return;
            double[] xs = { -3.35, -2.70, -2.05 };
            foreach (string robot in new[] { "robot_1", "robot_2", "robot_3" })
                for (int i = 0; i < xs.Length; i++)
                {
                    string name = "Trạm sạc " + (i + 1);
                    bool exists = Array.Exists(operatorStore.GetDestinations(robot, MapIdentity), p => p.Name == name);
                    if (!exists) operatorStore.SaveDestination(null, robot, MapIdentity, name,
                        new MapPose { X = xs[i], Y = -2.33125, Yaw = Math.PI / 2 });
                }
            File.WriteAllText(marker, loadedLayout.MapIdentity);
        }
        #endregion

    }

}
