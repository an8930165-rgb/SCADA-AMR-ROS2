// 14 · Lệnh và đồng bộ phản hồi
// Quản lý socket điều khiển, ID lệnh, retry, timeout, lease và snapshot điều hướng. Phản hồi ROS quyết định trạng thái thực của lệnh.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Runtime.Serialization;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using SCADA_AMR.Models;

namespace SCADA_AMR.Networking
{
    // Kênh UDP v2 chuyển lệnh nghiệp vụ sang ROS bridge và liên tục đối chiếu kết quả đã nhận.
    // request_id nhận diện lần trao đổi, command_id nhận diện lệnh, client_id nhận diện ứng dụng lâu dài.
    /// <summary>Version-2 command channel. Disconnect never cancels the ROS action.</summary>
    public sealed partial class UdpControlClient : IDisposable
    {
        #region Khối A · Trạng thái, truyền nhận, timeout, xác nhận và lắp trang UDP
        // Chỉ dùng trạng thái dưới 2 giây; một lần hỏi chờ 900 ms và tối đa 24 yêu cầu đang chờ.
        private const int FreshMilliseconds = 2000, RequestTimeout = 900, MaximumPending = 24;
        // await nhường luồng trong lúc chờ mạng; gate chỉ khóa những đoạn cập nhật trạng thái dùng chung.
        private readonly object gate = new object();
        private readonly string clientId;
        private readonly TrafficGeometryCache trafficGeometry;
        private Session session, lastSession;
        private LayoutInfo expectedLayout;
        // null giữ client thư viện tương thích cũ; Form sản phẩm luôn gán bố cục đã nạp.
        public void SetExpectedLayout(LayoutInfo value)
        { lock (gate) expectedLayout = value == null ? null : value.Copy(); }
        private long sessionCounter, highestSequence;
        private bool disposed;
        // TCS nối vòng nhận UDP với tác vụ Exchange đang chờ, còn SentAt dùng đo RTT và quá hạn.
        private sealed class Pending
        {
            internal ControlRequest Request;
            internal long SentAt;
            internal TaskCompletionSource<ControlReply> Completion;
        }
        // Mỗi lần Start tạo vùng trạng thái riêng để tác vụ nền của phiên cũ không tác động phiên mới.
        // bridge_id là epoch của server; lease là quyền gửi lệnh có hạn; Watched là lệnh cần đối chiếu.
        private sealed class Session
        {
            internal long Id;
            internal string RobotId, BridgeId, LeaseId;
            internal UdpClient Socket;
            internal readonly CancellationTokenSource Cancellation = new CancellationTokenSource();
            internal readonly Dictionary<string, Pending> Pending = new Dictionary<string, Pending>();
            internal readonly Dictionary<string, ManualReplyWatch> ManualPending=new Dictionary<string, ManualReplyWatch>();
            internal readonly HashSet<string> ManualRejected=new HashSet<string>();
            internal readonly Dictionary<string, ControlCommand> Commands = new Dictionary<string, ControlCommand>();
            internal readonly Dictionary<string, Admission> Admissions = new Dictionary<string, Admission>();
            internal readonly HashSet<string> Watched = new HashSet<string>();
            internal readonly HashSet<string> Recovered = new HashSet<string>();
            internal readonly HashSet<string> UnavailableCommands = new HashSet<string>();
            internal readonly HashSet<string> RetiredBridges = new HashSet<string>();
            internal readonly PathAssembler Assembly = new PathAssembler();
            internal ControlSnapshot State;
            internal LayoutInfo Layout;
            internal long LayoutAt, LayoutPollAt;
            internal bool LayoutBusy;
            // Dữ liệu traffic có lịch hỏi và tuổi riêng; lỗi trang vùng không làm mất lease điều khiển.
            internal TrafficSnapshot Traffic;
            internal long TrafficAt, TrafficPollAt;
            internal bool CorridorUnsupported;
            internal bool TrafficBusy, TrafficUnsupported, LegacyTraffic;
            internal RobotInfo[] Robots = new RobotInfo[0];
            internal PathPoint[] Path = new PathPoint[0];
            internal string PathId, PathState = "missing", PendingNavigationId, PendingPoseId;
            internal double? PathAge, PathConfirmationAge;
            internal string PathConfirmationState;
            internal long StartedAt, StateAt, LeaseAt, PathAt, ReadinessNotBefore, Sent, Received, TimedOut, Retried, SequenceFloor, StateRequestedAt;
            internal DateTime? StateUtc;
            internal int LeaseMilliseconds;
            internal double? Rtt;
            internal bool StateBusy, CatalogBusy, PathBusy, CommandsBusy, MutationBusy;
            internal long StatePollAt, CatalogPollAt, PathPollAt, CommandsPollAt, LastNoiseAt;
        }
        // Ghi sequence và cửa sổ lease lúc gửi để xét một lệnh mất ACK sau khi quyền gửi đã hết hạn.
        private sealed class Admission
        {
            internal long Sequence, LeaseStarted;
            internal int LeaseDuration;
        }
        // Tách phản hồi error hợp lệ của giao thức khỏi lỗi socket, timeout hoặc JSON không hợp lệ.
        private sealed class ProtocolError : Exception
        {
            internal string Reason;
            internal ProtocolError(string reason) : base(reason) { Reason = reason; }
        }
        public event EventHandler Updated;
        public event EventHandler<ControlCommandEventArgs> CommandChanged;
        public event EventHandler<ControlLogEventArgs> Log;
        // UUID client được giữ qua các lần mở ứng dụng, phục vụ quyền sở hữu và sequence phía bridge.
        public UdpControlClient(string clientId = null) : this(clientId, new TrafficGeometryCache()) { }
        internal UdpControlClient(string clientId, TrafficGeometryCache geometry)
        {
            trafficGeometry = geometry;
            this.clientId = clientId ?? LoadDefaultClientId();
            StrictJson.HexId(this.clientId, "client_id", false);
            this.clientId = this.clientId.ToLowerInvariant();
        }
        // Màn hình chỉ đọc phiên đang mở; lastSession vẫn giữ kết quả lệnh để đối chiếu lịch sử.
        public ControlSnapshot Snapshot { get { lock (gate) return MakeSnapshot(session, session != null); } }
        // Đọc bản ghi đã đối chiếu, sao chép để giao diện không sửa nhật ký trong luồng mạng.
        public ControlCommand GetKnownCommand(string commandId)
        {
            lock (gate)
            {
                var current = session ?? lastSession; ControlCommand command;
                return current != null && commandId != null && current.Commands.TryGetValue(commandId, out command) ? ControlWire.Copy(command) : null;
            }
        }
        // Mở một đầu UDP unicast rồi chạy vòng nhận và polling song song để lấy state/lease trước khi gửi lệnh.
        public void Start(string serverIpv4, int port, string robotId = "robot_1")
        {
            IPAddress address;
            if (!IPAddress.TryParse(serverIpv4, out address) || address.AddressFamily != AddressFamily.InterNetwork ||
                address.Equals(IPAddress.Any) || address.Equals(IPAddress.Broadcast) || address.GetAddressBytes()[0] >= 224)
                throw new ArgumentException("Cần IPv4 hợp lệ của máy ROS.");
            if (port < 1 || port > 65535) throw new ArgumentOutOfRangeException("port");
            if (String.IsNullOrWhiteSpace(robotId) || Encoding.UTF8.GetByteCount(robotId) > 64) throw new ArgumentException("robot_id không hợp lệ.");
            Session current;
            lock (gate)
            {
                if (disposed) throw new ObjectDisposedException("UdpControlClient");
                if (session != null) throw new InvalidOperationException("Hãy đóng phiên hiện tại trước khi mở phiên mới.");
                var socket = new UdpClient(new IPEndPoint(IPAddress.Any, 0));
                try { socket.Connect(address, port); } catch { socket.Close(); throw; }
                current = new Session { Id = ++sessionCounter, RobotId = robotId, Socket = socket, StartedAt = Stopwatch.GetTimestamp() };
                session = lastSession = current;
            }
            PublishLog(current, "INFO", "Mở kênh điều khiển; đang đồng bộ trạng thái và quyền gửi lệnh.");
            PublishUpdated(current);
            _ = ReceiveLoop(current);
            _ = PollLoop(current);
        }
        // Khôi phục lịch sử bằng cách hỏi lại command_id; không phát lại navigate/initial_pose đã lưu trên đĩa.
        /// <summary>Observe persisted unfinished trips after Start; never resend their mutations.</summary>
        public void TrackCommands(IEnumerable<ControlCommand> commands)
        {
            if (commands == null) return;
            Session current;
            var notifications = new List<ControlCommand>();
            lock (gate)
            {
                current = session;
                if (current == null) throw new InvalidOperationException("Cần mở phiên trước khi khôi phục lịch sử.");
                // Giữ tối đa 14 lệnh khôi phục, chừa 2 vị trí trong giới hạn theo dõi cho active/latest của server.
                // Reserve two watch slots for server-reported active/latest commands.
                foreach (var saved in commands.Where(c => c != null && !c.IsTerminal && c.RobotId == current.RobotId)
                    .OrderByDescending(c => c.UpdatedUtc).Take(14))
                {
                    Guid commandId, bridgeId;
                    if (!Guid.TryParseExact(saved.CommandId, "N", out commandId) ||
                        !Guid.TryParseExact(saved.BridgeId, "N", out bridgeId) ||
                        (saved.Kind != "navigate" && saved.Kind != "initial_pose" && saved.Kind != "cancel")) continue;
                    string id = commandId.ToString("N");
                    if (current.Commands.ContainsKey(id) || current.Recovered.Count >= 14) continue;
                    var recovered = ControlWire.Copy(saved);
                    recovered.CommandId = id; recovered.BridgeId = bridgeId.ToString("N");
                    recovered.State = "unknown"; recovered.Reason = "awaiting_reconciliation";
                    current.Commands[id] = recovered;
                    current.Recovered.Add(id);
                    if (current.BridgeId != null) RestoreRecovered(current, notifications);
                }
            }
            foreach (var command in notifications) PublishCommand(current, command);
            PublishUpdated(current);
        }
        // Chỉ đối chiếu lệnh thuộc cùng epoch bridge; bridge đổi thì nhật ký cũ không xác nhận kết quả hiện tại.
        // Giữ khóa điều hướng/khởi tạo cục bộ trong khi còn lệnh chưa biết kết quả.
        private static void RestoreRecovered(Session current, List<ControlCommand> notifications)
        {
            foreach (var id in current.Recovered.ToArray())
            {
                var recovered = current.Commands[id];
                if (recovered.BridgeId != current.BridgeId)
                {
                    recovered.State = "unknown"; recovered.Reason = "bridge_changed"; recovered.UpdatedUtc = DateTime.UtcNow;
                    notifications.Add(ControlWire.Copy(recovered)); current.Recovered.Remove(id);
                    ForgetUnavailable(current, id);
                    continue;
                }
                Watch(current, id);
                if (recovered.Kind == "navigate" && current.PendingNavigationId == null) current.PendingNavigationId = id;
                if (recovered.Kind == "initial_pose" && current.PendingPoseId == null) current.PendingPoseId = id;
            }
        }
        // Các API thao tác kiểm tra pose theo mét/radian rồi chuẩn hóa yaw về [-pi, pi] trước khi gửi.
        public Task<ControlCommand> NavigateAsync(double x, double y, double yaw, string label)
        { ControlWire.ValidatePose(x, y, yaw, label); return Mutate("navigate", new MapPose { X = x, Y = y, Yaw = NormalizeYaw(yaw) }, label); }
        public Task<ControlCommand> SetInitialPoseAsync(double x, double y, double yaw)
        { ControlWire.ValidatePose(x, y, yaw, null); return Mutate("initial_pose", new MapPose { X = x, Y = y, Yaw = NormalizeYaw(yaw) }, null); }
        public Task<ControlCommand> CancelAsync() { return Mutate("cancel", null, null); }
        // Kiểm tra bản nháp dùng chung socket v2 nhưng không gửi lease/sequence và không ghi nhật ký lệnh.
        // Robot, phiên và bridge phải còn trùng khi nhận để kết quả cũ không được dùng ở kết nối mới.
        public async Task<GoalValidation> ValidateGoalAsync(double x, double y, double yaw, CancellationToken cancellation = default(CancellationToken))
        {
            ControlWire.ValidatePose(x, y, yaw, null);
            Session current; ControlRequest request; string bridge;
            lock (gate)
            {
                current = session;
                if (current == null || current.BridgeId == null) throw new InvalidOperationException("Chưa đồng bộ bridge để kiểm tra đích.");
                bridge = current.BridgeId;
                request = NewRequest(current, "validate_goal");
                request.Pose = new MapPose { X = x, Y = y, Yaw = NormalizeYaw(yaw) };
            }
            cancellation.ThrowIfCancellationRequested();
            var reply = await Exchange(current, request).ConfigureAwait(false);
            cancellation.ThrowIfCancellationRequested();
            lock (gate)
            {
                EnsureEpoch(current, bridge);
                var result = reply.Validation;
                if (result == null) throw new InvalidOperationException("ROS không trả kết quả kiểm tra đích.");
                result.SessionId = current.Id;
                return result;
            }
        }
        // Mọi lệnh thay đổi robot đi qua một điểm kiểm tra quyền và chốt MutationBusy dưới gate.
        // Ghi trạng thái unknown/awaiting_ack trước khi gửi để UI và lịch sử phản ánh sự chưa xác nhận.
        private async Task<ControlCommand> Mutate(string kind, MapPose pose, string label)
        {
            Session current;
            ControlRequest request;
            ControlCommand initial;
            long leaseStarted;
            int leaseDuration;
            lock (gate)
            {
                current = session;
                if (current == null) throw new InvalidOperationException("Chưa mở kênh điều khiển.");
                var snapshot = MakeSnapshot(current, true);
                bool allowed = kind == "navigate" ? snapshot.CanNavigate : kind == "cancel" ? snapshot.CanCancel : snapshot.CanInitialize;
                if (!allowed) throw new InvalidOperationException("Chưa thể gửi lệnh: " + snapshot.Reason);
                current.MutationBusy = true;
                request = NewRequest(current, kind);
                request.BridgeId = current.BridgeId; request.LeaseId = current.LeaseId;
                // Sequence tăng từ mức sàn server đã báo, ngăn lệnh cũ thực thi sau một lệnh mới của client.
                request.CommandId = Guid.NewGuid().ToString("N"); request.CommandSequence = checked(++highestSequence);
                request.Pose = pose; request.Label = label;
                // Cancel nhắm đúng lệnh đang active, tránh vô tình hủy goal khác xuất hiện sau đó.
                if (kind == "cancel") request.TargetCommandId = current.State.ActiveCommandId;
                // Chốt lease gắn với request này; polling có thể nhận lease mới nhưng retry vẫn dùng lease ban đầu.
                // Hạn của lease đã cấp không kéo dài theo các lần polling state sau đó.
                leaseStarted = current.LeaseAt; leaseDuration = current.LeaseMilliseconds;
                var now = DateTime.UtcNow;
                initial = new ControlCommand { CommandId = request.CommandId, RobotId = current.RobotId, BridgeId = current.BridgeId,
                    Kind = kind, State = "unknown", Reason = "awaiting_ack", CreatedUtc = now, UpdatedUtc = now, Target = ControlWire.Copy(pose) };
                if (initial.Target != null) initial.Target.Label = label;
                // Một khởi tạo chủ động mới thay lần trước đã hết thời gian xác nhận AMCL; lịch sử cũ vẫn giữ.
                if (kind == "initial_pose")
                {
                    // A new explicit estimate supersedes older timed-out estimates; retain
                    // their unknown history without polling records that cannot confirm now.
                    foreach (var id in current.Watched.Where(id => current.Commands.ContainsKey(id) &&
                        current.Commands[id].Kind == "initial_pose" && current.Commands[id].State == "unknown" &&
                        current.Commands[id].Reason == "amcl_confirmation_timeout").ToArray())
                    { ForgetUnavailable(current, id); current.Admissions.Remove(id); current.Recovered.Remove(id); }
                }
                current.Commands[initial.CommandId] = initial;
                current.Admissions[initial.CommandId] = new Admission { Sequence = request.CommandSequence.Value, LeaseStarted = leaseStarted, LeaseDuration = leaseDuration };
                current.Watched.Add(initial.CommandId);
                if (kind == "navigate") current.PendingNavigationId = initial.CommandId;
                if (kind == "initial_pose") current.PendingPoseId = initial.CommandId;
                // Chặn dùng state lấy trước thời điểm thao tác; phải có vòng hỏi state mới để mở quyền lại.
                current.ReadinessNotBefore = Stopwatch.GetTimestamp();
            }
            PublishCommand(current, initial);
            PublishUpdated(current);
            try
            {
                byte[] bytes = request.Serialize();
                // Serialize một lần và tái dùng cùng byte; bridge nhận ra retry của cùng lệnh để không thực thi hai lần.
                // Chỉ retry khi còn đủ lease cho một lần chờ 900 ms cộng biên 150 ms.
                // Keep command ID, request ID, sequence and canonical payload identical for every retry.
                for (int attempt = 0; attempt < 3; attempt++)
                {
                    lock (gate)
                    {
                        EnsureCurrent(current);
                        if (current.BridgeId != request.BridgeId || Milliseconds(leaseStarted) + RequestTimeout + 150 >= leaseDuration) break;
                        if (attempt > 0) current.Retried++;
                    }
                    try
                    {
                        var reply = await Exchange(current, request, bytes).ConfigureAwait(false);
                        if (reply.Command != null && reply.Command.CommandId == request.CommandId)
                        {
                            ApplyCommand(current, reply.Command);
                            lock (gate) return ControlWire.Copy(current.Commands[request.CommandId]);
                        }
                        break;
                    }
                    catch (TimeoutException) { }
                    catch (SocketException) { }
                    catch (ProtocolError error)
                    {
                        PublishLog(current, "ERROR", "Lệnh chưa xác nhận: " + error.Reason + "; truy vấn lại cùng mã lệnh.");
                        break;
                    }
                }
                // Mất ACK không chứng minh ROS chưa nhận lệnh: hỏi get_command theo cùng ID để xác định kết quả.
                // ACK loss is uncertainty: never invent a new command ID or blindly replay after reconnect.
                try
                {
                    lock (gate) { EnsureCurrent(current); if (current.BridgeId != request.BridgeId) throw new OperationCanceledException("Bridge đã thay phiên."); }
                    var query = NewRequest(current, "get_command"); query.CommandId = request.CommandId;
                    var reply = await Exchange(current, query).ConfigureAwait(false);
                    if (reply.Command != null) ApplyCommand(current, reply.Command);
                }
                catch (Exception error) when (Expected(error)) { PublishLog(current, "INFO", "Chưa xác nhận lệnh; tiếp tục đối chiếu trạng thái khi kết nối phục hồi."); }
                lock (gate)
                {
                    ControlCommand value;
                    if (current.Commands.TryGetValue(request.CommandId, out value)) return ControlWire.Copy(value);
                    initial.Reason = "bridge_changed"; return ControlWire.Copy(initial);
                }
            }
            finally
            {
                lock (gate) { if (ReferenceEquals(session, current)) current.MutationBusy = false; }
                PublishUpdated(current);
            }
        }
        // Lên lịch state/lệnh 500 ms, danh mục 5 giây, metadata đường đi 250 ms; cờ Busy ngăn hỏi trùng mỗi nhóm.
        // Vòng điều phối chỉ chờ 50 ms, các lần trao đổi tự chạy bất đồng bộ ngoài gate.
        // Các truy vấn chỉ đọc có thể chạy đồng thời; riêng thay đổi robot được tuần tự hóa bằng MutationBusy.
        private async Task PollLoop(Session current)
        {
            try
            {
                while (!current.Cancellation.IsCancellationRequested)
                {
                    bool state = false, catalog = false, path = false, commands = false, traffic = false, layout = false;
                    lock (gate)
                    {
                        if (!ReferenceEquals(session, current)) return;
                        long now = Stopwatch.GetTimestamp();
                        if (!current.StateBusy && Due(current.StatePollAt, ScadaRefreshRates.ControlStateMilliseconds)) { current.StateBusy = true; current.StatePollAt = now; state = true; }
                        if (current.BridgeId != null)
                        {
                            if (expectedLayout != null && !current.LayoutBusy && Due(current.LayoutPollAt, 1000))
                            { current.LayoutBusy = true; current.LayoutPollAt = now; layout = true; }
                            if (!current.CatalogBusy && Due(current.CatalogPollAt, 5000)) { current.CatalogBusy = true; current.CatalogPollAt = now; catalog = true; }
                            if (!current.PathBusy && Due(current.PathPollAt, ScadaRefreshRates.PathMilliseconds)) { current.PathBusy = true; current.PathPollAt = now; path = true; }
                            if (!current.TrafficBusy && !current.TrafficUnsupported && Due(current.TrafficPollAt, ScadaRefreshRates.TrafficMilliseconds))
                            { current.TrafficBusy = true; current.TrafficPollAt = now; traffic = true; }
                            if (!current.CommandsBusy && current.Watched.Count > 0 && Due(current.CommandsPollAt, 500)) { current.CommandsBusy = true; current.CommandsPollAt = now; commands = true; }
                        }
                    }
                    if (state) _ = PollState(current);
                    if (catalog) _ = PollCatalog(current);
                    if (layout) _ = PollLayout(current);
                    if (path) _ = PollPath(current);
                    if (traffic) _ = PollTraffic(current);
                    if (commands) _ = PollCommands(current);
                    PublishUpdated(current);
                    await Task.Delay(50, current.Cancellation.Token).ConfigureAwait(false);
                }
            }
            catch (OperationCanceledException) { }
        }
        // State là nguồn xác nhận epoch, lease và khả năng điều khiển; chỉ nhóm này được nhận epoch bridge mới.
        private async Task PollState(Session current)
        {
            long requestedAt = Stopwatch.GetTimestamp();
            try
            {
                var reply = await Exchange(current, NewRequest(current, "get_control_state")).ConfigureAwait(false);
                var changedCommands = new List<ControlCommand>();
                lock (gate)
                {
                    EnsureCurrent(current);
                    if (reply.State == null || current.RetiredBridges.Contains(reply.BridgeId)) return;
                    // Epoch mới làm vô hiệu trạng thái đường và các lệnh đang theo dõi từ bridge trước.
                    // Ghi epoch cũ vào danh sách loại bỏ để phản hồi UDP trễ không quay lùi phiên server.
                    if (current.BridgeId != reply.BridgeId)
                    {
                        if (current.BridgeId != null)
                        {
                            if (current.RetiredBridges.Count >= 64) throw new ProtocolError("too_many_bridge_resets_reconnect");
                            current.RetiredBridges.Add(current.BridgeId);
                            // Một bridge đổi epoch làm mất hiệu lực cache dùng chung của gateway.
                            trafficGeometry.Reset();
                            foreach (var command in current.Commands.Values.Where(c => !c.IsTerminal))
                            { command.State = "unknown"; command.Reason = "bridge_changed"; command.UpdatedUtc = DateTime.UtcNow; changedCommands.Add(ControlWire.Copy(command)); }
                        }
                        current.BridgeId = reply.BridgeId;
                        current.Watched.Clear(); current.PendingNavigationId = current.PendingPoseId = null;
                        current.Assembly.Reset(); ClearPath(current);
                        current.CatalogPollAt = 0;
                        current.Layout = null; current.LayoutAt = current.LayoutPollAt = 0;
                        current.Traffic = null; current.TrafficAt = current.TrafficPollAt = 0; current.TrafficUnsupported = current.LegacyTraffic = current.CorridorUnsupported = false;
                        RestoreRecovered(current, changedCommands);
                    }
                    if (current.State == null || current.State.GoalId != reply.State.GoalId || TerminalState(reply.State.State))
                    { current.Assembly.Reset(); ClearPath(current); }
                    current.State = reply.State;
                    current.SequenceFloor = reply.SequenceFloor; current.StateRequestedAt = requestedAt;
                    current.StateAt = Stopwatch.GetTimestamp(); current.StateUtc = DateTime.UtcNow;
                    current.LeaseId = reply.LeaseId; current.LeaseMilliseconds = reply.LeaseMilliseconds;
                    // Tính tuổi lease từ lúc gửi câu hỏi, nên thời gian truyền/nhận đã bị trừ khỏi quyền sử dụng.
                    // Conservatively start lease age at request send, not reply receive.
                    current.LeaseAt = requestedAt;
                    highestSequence = Math.Max(highestSequence, reply.SequenceFloor);
                    if (requestedAt >= current.ReadinessNotBefore) current.ReadinessNotBefore = 0;
                    if (reply.State.ActiveCommandId != null) current.UnavailableCommands.Remove(reply.State.ActiveCommandId);
                    Watch(current, reply.State.ActiveCommandId);
                    Watch(current, reply.State.LastCommandId);
                    ControlCommand poseCommand;
                    if (current.PendingPoseId != null && reply.State.CanInitialize &&
                        current.Commands.TryGetValue(current.PendingPoseId, out poseCommand) &&
                        poseCommand.State == "unknown" && poseCommand.Reason == "amcl_confirmation_timeout")
                        current.PendingPoseId = null; // Only an explicit new initialization; never replay automatically.
                }
                foreach (var command in changedCommands) PublishCommand(current, command);
                PublishUpdated(current);
            }
            catch (Exception error) when (Expected(error)) { Noise(current, "STATE", error.Message); }
            finally { lock (gate) current.StateBusy = false; }
        }
        // Danh mục robot phải thuộc epoch hiện tại trước khi cập nhật lựa chọn trên giao diện.
        private async Task PollLayout(Session current)
        {
            try
            {
                var reply = await Exchange(current, NewRequest(current, "get_layout")).ConfigureAwait(false);
                lock (gate)
                {
                    EnsureEpoch(current, reply.BridgeId);
                    if (reply.Layout != null) { current.Layout = reply.Layout; current.LayoutAt = Stopwatch.GetTimestamp(); }
                }
                PublishUpdated(current);
            }
            catch (Exception error) when (Expected(error)) { Noise(current, "LAYOUT", error.Message); }
            finally { lock (gate) current.LayoutBusy = false; }
        }

        private async Task PollCatalog(Session current)
        {
            try
            {
                var reply = await Exchange(current, NewRequest(current, "get_robots")).ConfigureAwait(false);
                lock (gate) { EnsureEpoch(current, reply.BridgeId); current.Robots = reply.Robots; }
                PublishUpdated(current);
            }
            catch (Exception error) when (Expected(error)) { Noise(current, "CATALOG", error.Message); }
            finally { lock (gate) current.CatalogBusy = false; }
        }
        // Traffic freshness never grants or revokes command leases. Publish only complete
        // catalogs; page occupancy is sampled independently and is not an atomic snapshot.
        // Hỏi get_traffic từ offset 0 rồi tăng theo số vùng đã nhận; chỉ công bố khi ghép đủ toàn bộ.
        // Các trang là mẫu ở thời điểm khác nhau, nên ảnh ghép phục vụ quan sát, không cấp quyền di chuyển.
        private async Task PollTraffic(Session current)
        {
            try
            {
                if (!current.CorridorUnsupported)
                {
                    try { await PollCorridor(current).ConfigureAwait(false); return; }
                    catch (ProtocolError error)
                    {
                        if (error.Reason != "unsupported_type") throw;
                        lock (gate) { EnsureCurrent(current); current.CorridorUnsupported = true; }
                    }
                }
                if (!current.LegacyTraffic)
                {
                    try { await PollCompactTraffic(current).ConfigureAwait(false); return; }
                    catch (ProtocolError error)
                    {
                        if (error.Reason != "unsupported_type") return;
                        lock (gate) { EnsureCurrent(current); current.LegacyTraffic = true; }
                    }
                }
                // Tương thích bridge cũ: vẫn ghép đủ get_traffic, không giả định có tính năng mới.
                await PollLegacyTraffic(current).ConfigureAwait(false);
            }
            catch (Exception error) when (Expected(error)) { }
            finally { lock (gate) current.TrafficBusy = false; }
        }

        // Một ảnh chụp phân trang cho riêng robot; không ghép dải từ nhiều revision/epoch.
        private async Task PollCorridor(Session current)
        {
            string bridge; long requestedAt = Stopwatch.GetTimestamp();
            lock (gate) { EnsureCurrent(current); bridge = current.BridgeId; }
            var rows = new List<PathPoint>(); TrafficCorridorPage first = null;
            for (int number = 0; number < 4096; number++)
            {
                var request = NewRequest(current, "get_traffic_corridor"); request.Offset = rows.Count;
                if (first != null) request.CorridorSnapshotId = first.SnapshotId;
                var page = (await Exchange(current, request).ConfigureAwait(false)).Corridor;
                lock (gate) EnsureEpoch(current, bridge);
                if (page == null || page.Offset != rows.Count || first != null &&
                    (page.SnapshotId != first.SnapshotId || page.Total != first.Total ||
                     page.Snapshot.CorridorRadius != first.Snapshot.CorridorRadius))
                    throw new ProtocolError("corridor_snapshot_changed");
                first = first ?? page; rows.AddRange(page.Points);
                if (rows.Count == first.Total)
                {
                    var snapshot = first.Snapshot; snapshot.Corridor = rows.ToArray();
                    lock (gate) { EnsureEpoch(current, bridge); current.Traffic = snapshot; current.TrafficAt = requestedAt; }
                    PublishUpdated(current); return;
                }
                if (page.Points.Length == 0) throw new ProtocolError("corridor_page_empty");
            }
            throw new ProtocolError("corridor_page_limit");
        }

        private async Task PollCompactTraffic(Session current)
        {
            string bridge;
            long requestedAt = Stopwatch.GetTimestamp();
            lock (gate) { EnsureCurrent(current); bridge = current.BridgeId; }
            var request = NewRequest(current, "get_traffic_state"); request.Offset = 0;
            var first = (await Exchange(current, request).ConfigureAwait(false)).TrafficState;
            if (first == null || first.Offset != 0) throw new ProtocolError("traffic_page_invalid");
            lock (gate) EnsureEpoch(current, bridge);
            var geometry = await trafficGeometry.GetAsync(first.GeometryId,
                () => LoadTrafficGeometry(current, bridge, first.GeometryId)).ConfigureAwait(false);
            lock (gate) EnsureEpoch(current, bridge);
            var zones = geometry.Select(z => new TrafficZone { Id = z.Id, XMin = z.XMin, YMin = z.YMin,
                XMax = z.XMax, YMax = z.YMax, State = "free" }).ToArray();
            var seen = new HashSet<int>(); int count = 0; var page = first;
            // Tối đa 128 trang, kể cả server chỉ trả một hàng/trang. Mỗi trang phải tiến offset.
            for (int number = 0; number < 128; number++)
            {
                if (page.GeometryId != first.GeometryId || page.Revision != first.Revision || page.Total != first.Total || page.Offset != count)
                    throw new ProtocolError("traffic_revision_changed");
                foreach (var row in page.Rows)
                {
                    if (row.Index >= zones.Length || !seen.Add(row.Index)) throw new ProtocolError("traffic_zone_invalid");
                    zones[row.Index].Owner = row.Owner; zones[row.Index].State = row.State;
                }
                count += page.Rows.Length;
                if (count == first.Total)
                {
                    var snapshot = first.Snapshot; snapshot.Zones = zones;
                    snapshot.Owned = zones.Where(z => z.Owner == current.RobotId).Select(z => z.Id).ToArray();
                    lock (gate) { EnsureEpoch(current, bridge); current.Traffic = snapshot; current.TrafficAt = requestedAt; }
                    PublishUpdated(current); return;
                }
                if (page.Rows.Length == 0) throw new ProtocolError("traffic_page_empty");
                request = NewRequest(current, "get_traffic_state"); request.Offset = count;
                page = (await Exchange(current, request).ConfigureAwait(false)).TrafficState;
                lock (gate) EnsureEpoch(current, bridge);
                if (page == null) throw new ProtocolError("traffic_page_invalid");
            }
            throw new ProtocolError("traffic_page_limit");
        }

        private async Task<TrafficZone[]> LoadTrafficGeometry(Session current, string bridge, string id)
        {
            var zones = new List<TrafficZone>(); int total = -1;
            for (int number = 0; number < 128; number++)
            {
                var request = NewRequest(current, "get_traffic_geometry"); request.Offset = zones.Count;
                var page = (await Exchange(current, request).ConfigureAwait(false)).Geometry;
                lock (gate) EnsureEpoch(current, bridge);
                if (page == null || page.GeometryId != id || page.Offset != zones.Count || total >= 0 && page.Total != total)
                    throw new ProtocolError("traffic_geometry_changed");
                total = page.Total; zones.AddRange(page.Zones);
                if (zones.Select(z => z.Id).Distinct().Count() != zones.Count) throw new ProtocolError("traffic_zone_duplicate");
                if (zones.Count == total) return zones.ToArray();
                if (page.Zones.Length == 0) throw new ProtocolError("traffic_page_empty");
            }
            throw new ProtocolError("traffic_page_limit");
        }

        private async Task PollLegacyTraffic(Session current)
        {
            string bridge;
            long requestedAt = Stopwatch.GetTimestamp();
            lock (gate) { if (!ReferenceEquals(session, current)) return; bridge = current.BridgeId; }
            try
            {
                var zones = new List<TrafficZone>(); var owned = new HashSet<string>(); TrafficSnapshot snapshot = null; int total = -1;
                do
                {
                    var request = NewRequest(current, "get_traffic"); request.Offset = zones.Count;
                    var reply = await Exchange(current, request).ConfigureAwait(false);
                    lock (gate) EnsureEpoch(current, bridge);
                    var page = reply.Traffic;
                    if (page == null || page.Offset != zones.Count || total >= 0 && page.Total != total)
                        throw new ProtocolError("traffic_catalog_changed");
                    if (snapshot == null) { snapshot = page.Snapshot; total = page.Total; }
                    if (page.Snapshot.Zones.Length == 0 && zones.Count < total)
                        throw new ProtocolError("traffic_page_empty");
                    zones.AddRange(page.Snapshot.Zones);
                    foreach (var id in page.Snapshot.Owned) owned.Add(id);
                    if (zones.Select(z => z.Id).Distinct().Count() != zones.Count)
                        throw new ProtocolError("traffic_zone_duplicate");
                } while (zones.Count < total);
                snapshot.Zones = zones.ToArray();
                // Owned được hợp nhất từ từng trang bằng HashSet để mỗi ID chỉ xuất hiện một lần.
                snapshot.Owned = owned.ToArray();
                lock (gate) { EnsureEpoch(current, bridge); current.Traffic = snapshot; current.TrafficAt = requestedAt; }
                PublishUpdated(current);
            }
            catch (ProtocolError error)
            {
                // Bridge cũ chưa có get_traffic: ngừng hỏi traffic đến khi đổi phiên, các kênh khác vẫn hoạt động.
                if (error.Reason == "unsupported_type")
                {
                    lock (gate)
                    {
                        if (ReferenceEquals(session, current) && current.BridgeId == bridge)
                        { current.TrafficUnsupported = true; current.Traffic = null; current.TrafficAt = 0; }
                    }
                    PublishUpdated(current);
                }
                // Read-only traffic failures are reflected by age; they must not flood
                // the command log or hide an otherwise healthy control-state channel.
            }
            catch (Exception error) when (Expected(error)) { }
            finally { lock (gate) current.TrafficBusy = false; }
        }
        // Hỏi tối đa 16 lệnh song song; một phản hồi bị mất không chặn cập nhật kết quả của các lệnh còn lại.
        private async Task PollCommands(Session current)
        {
            try
            {
                string[] ids;
                lock (gate) { EnsureCurrent(current); ids = current.Watched.Take(16).ToArray(); }
                // Bounded concurrency keeps a missing response from blocking other command outcomes.
                await Task.WhenAll(ids.Select(id => PollCommand(current, id))).ConfigureAwait(false);
            }
            catch (Exception error) when (Expected(error)) { Noise(current, "COMMAND", error.Message); }
            finally { lock (gate) current.CommandsBusy = false; }
        }
        // Nếu server không còn bản ghi command_id, chỉ ReconcileMissing mới quyết định giải phóng khóa cục bộ.
        private async Task PollCommand(Session current, string id)
        {
            try
            {
                var query = NewRequest(current, "get_command"); query.CommandId = id;
                var reply = await Exchange(current, query).ConfigureAwait(false);
                if (reply.Command != null) ApplyCommand(current, reply.Command);
            }
            catch (ProtocolError error)
            {
                if (error.Reason == "unknown_command") ReconcileMissing(current, id);
                else Noise(current, "COMMAND", error.Message);
            }
            catch (Exception error) when (Expected(error)) { Noise(current, "COMMAND", error.Message); }
        }
        // unknown_command chưa đủ để kết luận lệnh không chạy: UDP gửi cũ có thể vẫn đang tới server.
        // Chờ lease hết và một state được hỏi sau hạn đó để suy luận từ seq_floor hoặc ghi kết quả chưa biết.
        private void ReconcileMissing(Session current, string id)
        {
            ControlCommand changed = null;
            lock (gate)
            {
                EnsureCurrent(current);
                Admission attempt; ControlCommand command;
                if (!current.Commands.TryGetValue(id, out command))
                { ForgetUnavailable(current, id); return; }
                if (command.BridgeId != current.BridgeId) return;
                if (current.Admissions.TryGetValue(id, out attempt))
                {
                    // A delayed mutation cannot execute after its lease. Require a fresh state
                    // requested after that deadline before interpreting a missing journal entry.
                    if (Milliseconds(attempt.LeaseStarted) <= attempt.LeaseDuration + 250 || current.State == null ||
                        Milliseconds(current.StateAt) >= FreshMilliseconds ||
                        (current.StateRequestedAt - attempt.LeaseStarted) * 1000.0 / Stopwatch.Frequency <= attempt.LeaseDuration + 250) return;
                    // seq_floor chưa đến sequence đã gửi: server chưa nhận lệnh trước khi lease hết nên có thể từ chối cục bộ.
                    // Nếu sequence đã được tiêu thụ mà nhật ký mất, giữ unknown vì không suy ra kết quả thực thi.
                    if (current.SequenceFloor < attempt.Sequence)
                    { command.State = "rejected"; command.Reason = "not_admitted_before_lease_expired"; }
                    else
                    {
                        if (!current.State.CanNavigate && !current.State.CanInitialize) return;
                        command.State = "unknown"; command.Reason = "result_record_unavailable";
                    }
                }
                // Với lệnh khôi phục không còn mốc lease cũ, chờ 3,25 giây và state mới để vượt hạn lease tối đa 3 giây.
                else if (current.Recovered.Contains(id))
                {
                    // The old app's lease can live at most 3 s. Wait out that bound and
                    // observe a newer server state before releasing a recovered local lock.
                    if (Milliseconds(current.StartedAt) <= 3250 || current.State == null ||
                        Milliseconds(current.StateAt) >= FreshMilliseconds ||
                        (current.StateRequestedAt - current.StartedAt) * 1000.0 / Stopwatch.Frequency <= 3250) return;
                    command.State = "unknown"; command.Reason = "result_record_unavailable";
                }
                else { ForgetUnavailable(current, id); return; }
                command.UpdatedUtc = DateTime.UtcNow; changed = ControlWire.Copy(command);
                if (current.PendingNavigationId == id) current.PendingNavigationId = null;
                if (current.PendingPoseId == id) current.PendingPoseId = null;
                current.Admissions.Remove(id); current.Recovered.Remove(id);
                ForgetUnavailable(current, id);
                TrimCommands(current);
            }
            if (changed != null) PublishCommand(current, changed);
            PublishUpdated(current);
        }
        // Ngừng hỏi bản ghi không còn truy vấn được và lưu bộ nhớ loại bỏ có giới hạn để tránh hỏi lặp.
        private static void ForgetUnavailable(Session current, string id)
        {
            current.Watched.Remove(id);
            if (current.UnavailableCommands.Count >= 128) current.UnavailableCommands.Remove(current.UnavailableCommands.First());
            current.UnavailableCommands.Add(id);
        }
        // Đường đi được chia trang để mỗi datagram vừa giới hạn 1024 byte; chỉ công bố một đường đã ghép đủ.
        // Chốt bridge/goal khi bắt đầu và kiểm tra lại mỗi trang để không trộn đường của goal hoặc epoch khác.
        private async Task PollPath(Session current)
        {
            try
            {
                string bridge, goal;
                lock (gate)
                {
                    EnsureCurrent(current); bridge = current.BridgeId; goal = current.State == null ? null : current.State.GoalId;
                    current.Assembly.Reset();
                    if (goal == null || current.State == null || TerminalState(current.State.State)) { ClearPath(current); return; }
                }
                // Giới hạn số trang bảo đảm một vòng polling kết thúc ngay cả khi planner liên tục tạo đường mới.
                for (int pageNumber = 0; pageNumber < 24; pageNumber++)
                {
                    var query = NewRequest(current, "get_path");
                    lock (gate)
                    {
                        EnsureEpoch(current, bridge);
                        if (current.State.GoalId != goal) return;
                        query.PathId = current.Assembly.PathId; query.Offset = current.Assembly.NextOffset;
                    }
                    var reply = await Exchange(current, query).ConfigureAwait(false);
                    bool done = false;
                    lock (gate)
                    {
                        EnsureEpoch(current, reply.BridgeId);
                        if (current.BridgeId != bridge || current.State.GoalId != goal || TerminalState(current.State.State)) return;
                        var page = reply.Page;
                        if (page == null || page.GoalId != goal) { ClearPath(current); return; }
                        // stale có thể giữ đường hoàn chỉnh cùng ID để hiển thị tuổi; missing hoặc ID khác phải bỏ đường cũ.
                        if (page.State != "fresh" && (page.ConfirmationState == null || page.State == "missing"))
                        {
                            current.Assembly.Reset();
                            if (page.State == "missing" || page.PathId != current.PathId) ClearPath(current);
                            UpdatePathMetadata(current, page); done = true;
                        }
                        else if (pageNumber == 0 && page.PathId == current.PathId && page.Total == current.Path.Length && current.Path.Length > 0)
                        {
                            // path_id nhận diện hình học bất biến. Chỉ trang đầu đủ cập nhật tuổi đường đã cache.
                            // Goal và bridge đã được kiểm tra ở trên nên không tái dùng đường của chuyến khác.
                            UpdatePathMetadata(current, page); done = true;
                        }
                        else
                        {
                            var assembled = current.Assembly.Add(bridge, page);
                            if (assembled != null)
                            {
                                current.Path = assembled; current.PathId = page.PathId;
                                UpdatePathMetadata(current, page); done = true;
                            }
                            else if (page.Points.Length == 0) return;
                        }
                    }
                    if (done) { PublishUpdated(current); return; }
                }
                Noise(current, "PATH", "Đường thay đổi liên tục; giữ đường hoàn chỉnh gần nhất với trạng thái tuổi dữ liệu.");
            }
            catch (Exception error) when (Expected(error)) { Noise(current, "PATH", error.Message); }
            finally { lock (gate) current.PathBusy = false; }
        }
        // Cài pending theo request_id trước khi gửi, chờ TCS hoặc timeout rồi luôn dọn đúng đối tượng đã đăng ký.
        // RunContinuationsAsynchronously ngăn tác vụ chờ chạy tiếp ngay trong gate của vòng nhận.
        private async Task<ControlReply> Exchange(Session current, ControlRequest request, byte[] encoded = null)
        {
            var data = encoded ?? request.Serialize();
            var pending = new Pending { Request = request, SentAt = Stopwatch.GetTimestamp(),
                Completion = new TaskCompletionSource<ControlReply>(TaskCreationOptions.RunContinuationsAsynchronously) };
            lock (gate)
            {
                EnsureCurrent(current);
                if (current.Pending.Count >= MaximumPending) throw new InvalidOperationException("Hàng đợi UDP đã đầy.");
                if (current.Pending.ContainsKey(request.RequestId)) throw new InvalidOperationException("request_id đang chờ phản hồi.");
                current.Pending.Add(request.RequestId, pending); current.Sent++;
            }
            try
            {
                await current.Socket.SendAsync(data, data.Length).ConfigureAwait(false);
                if (request.CommandSequence.HasValue) PublishLog(current, "TX", Encoding.UTF8.GetString(data));
                // Cancellation của phiên đóng làm kết thúc việc chờ; không kéo timeout sang một phiên Start mới.
                var timeout = Task.Delay(RequestTimeout, current.Cancellation.Token);
                if (await Task.WhenAny(pending.Completion.Task, timeout).ConfigureAwait(false) != pending.Completion.Task)
                {
                    lock (gate) { EnsureCurrent(current); current.TimedOut++; }
                    throw new TimeoutException("Quá hạn " + request.Type + ".");
                }
                return await pending.Completion.Task.ConfigureAwait(false);
            }
            finally
            {
                lock (gate)
                {
                    Pending existing;
                    if (current.Pending.TryGetValue(request.RequestId, out existing) && ReferenceEquals(existing, pending)) current.Pending.Remove(request.RequestId);
                }
            }
        }
        // Chỉ phản hồi hợp lệ, còn hạn, đúng robot/request/loại và epoch mới được hoàn thành Exchange.
        private async Task ReceiveLoop(Session current)
        {
            while (!current.Cancellation.IsCancellationRequested)
            {
                UdpReceiveResult incoming;
                try { incoming = await current.Socket.ReceiveAsync().ConfigureAwait(false); }
                catch (ObjectDisposedException) { return; }
                catch (SocketException error)
                {
                    Noise(current, "SOCKET", error.Message);
                    try { await Task.Delay(100, current.Cancellation.Token).ConfigureAwait(false); } catch (OperationCanceledException) { return; }
                    continue;
                }
                try
                {
                    var reply = ControlWire.Parse(incoming.Buffer);
                    if(HandleManualReply(current,reply))continue;
                    bool mutation;
                    lock (gate)
                    {
                        if (!ReferenceEquals(session, current)) return;
                        Pending pending;
                        if (reply.RobotId != current.RobotId || !current.Pending.TryGetValue(reply.RequestId, out pending) || Milliseconds(pending.SentAt) >= RequestTimeout) continue;
                        // get_control_state được phép giới thiệu bridge mới; các loại khác phải khớp bridge đã đồng bộ.
                        if (!Matches(pending.Request, reply)) continue;
                        if (pending.Request.Type != "get_control_state" && reply.BridgeId != current.BridgeId) continue;
                        if (current.RetiredBridges.Contains(reply.BridgeId)) continue;
                        current.Received++; current.Rtt = Milliseconds(pending.SentAt);
                        mutation = pending.Request.CommandSequence.HasValue;
                        if (reply.Type == "error") pending.Completion.TrySetException(new ProtocolError(reply.Reason));
                        else pending.Completion.TrySetResult(reply);
                    }
                    if (mutation) PublishLog(current, "RX", Encoding.UTF8.GetString(incoming.Buffer));
                }
                catch (Exception error) when (error is SerializationException || error is System.Xml.XmlException || error is DecoderFallbackException || error is ArgumentException)
                { Noise(current, "IGNORE", "Bỏ gói điều khiển không hợp lệ: " + error.Message); }
            }
        }
        // Trạng thái cuối không bị phản hồi trễ ghi đè; Rank chặn lùi từ executing về accepted/received.
        // Sao chép target cũ khi bản ghi mới thiếu mục tiêu để lịch sử và giao diện vẫn có ngữ cảnh lệnh.
        private void ApplyCommand(Session current, ControlCommand command)
        {
            ControlCommand notification = null;
            lock (gate)
            {
                EnsureEpoch(current, command.BridgeId);
                ControlCommand previous;
                if (current.Commands.TryGetValue(command.CommandId, out previous))
                {
                    if (previous.IsTerminal || (Rank(command.State) < Rank(previous.State) && command.State != "rejected" && command.State != "unknown")) return;
                    command.CreatedUtc = previous.CreatedUtc;
                    if (command.Target == null) command.Target = ControlWire.Copy(previous.Target);
                    if (previous.State != command.State || previous.Reason != command.Reason || previous.GoalId != command.GoalId) notification = command;
                }
                else notification = command;
                current.Commands[command.CommandId] = command;
                // A fresh identical confirmation repairs persisted history marked unknown during UDP loss.
                notification = command;
                // Lệnh kết thúc rời danh sách polling và giải phóng khóa; cần state mới trước lần navigate/initialize sau.
                if (command.IsTerminal)
                {
                    current.Watched.Remove(command.CommandId);
                    current.Admissions.Remove(command.CommandId);
                    current.Recovered.Remove(command.CommandId);
                    if (current.PendingNavigationId == command.CommandId) { current.PendingNavigationId = null; current.ReadinessNotBefore = Stopwatch.GetTimestamp(); ClearPath(current); }
                    if (current.PendingPoseId == command.CommandId) { current.PendingPoseId = null; current.ReadinessNotBefore = Stopwatch.GetTimestamp(); }
                }
                else Watch(current, command.CommandId);
                TrimCommands(current);
            }
            if (notification != null) PublishCommand(current, notification);
            PublishUpdated(current);
        }
        // Giữ tối đa 128 kết quả cuối gần nhất và dọn bản ghi không cần theo dõi khi vượt tổng 256 lệnh.
        private static void TrimCommands(Session current)
        {
            foreach (var id in current.Commands.Values.Where(c => c.IsTerminal).OrderByDescending(c => c.UpdatedUtc).Skip(128).Select(c => c.CommandId).ToArray())
                current.Commands.Remove(id);
            foreach (var id in current.Commands.Values.Where(c => !current.Watched.Contains(c.CommandId) &&
                c.CommandId != current.PendingNavigationId && c.CommandId != current.PendingPoseId)
                .OrderBy(c => c.UpdatedUtc).Take(Math.Max(0, current.Commands.Count - 256)).Select(c => c.CommandId).ToArray())
            { current.Commands.Remove(id); current.Admissions.Remove(id); current.Recovered.Remove(id); }
        }
        // Chỉ theo dõi lệnh chưa kết thúc, chưa biết là không truy vấn được và còn chỗ trong giới hạn 16.
        private static void Watch(Session current, string id)
        {
            if (id == null || current.Watched.Count >= 16 || current.UnavailableCommands.Contains(id)) return;
            ControlCommand known;
            if (!current.Commands.TryGetValue(id, out known) || !known.IsTerminal) current.Watched.Add(id);
        }
        // Mỗi truy vấn mới có request_id riêng; mutation retry dùng lại request đã tạo để giữ nhận diện lệnh.
        private ControlRequest NewRequest(Session current, string type)
        {
            var request = new ControlRequest { Type = type, RequestId = Guid.NewGuid().ToString("N"), RobotId = current.RobotId, ClientId = clientId };
            if (current.Layout != null && (type == "navigate" || type == "cancel" || type == "initial_pose" || type == "warehouse_control" || type == "factory_control"))
            { request.LayoutId = current.Layout.LayoutId; request.LayoutRevision = current.Layout.Revision; }
            return request;
        }
        // Ghép loại yêu cầu với loại phản hồi; command_state còn phải mang đúng command_id đang hỏi/gửi.
        private static bool Matches(ControlRequest request, ControlReply reply)
        {
            if (reply.Type == "error") return true;
            if (request.Type == "get_operator_state" || request.Type == "fleet_stop" || request.Type == "manual_drive" || request.Type == "manual_stop") return reply.Type == "operator_state";
            if (request.Type == "get_control_state") return reply.Type == "control_state";
            if (request.Type == "get_analytics") return reply.Type == "analytics_page";
            if (request.Type == "get_wait_history") return reply.Type == "wait_history_page";
            if (request.Type == "get_robots") return reply.Type == "robots";
            if (request.Type == "get_factory_state") return reply.Type == "factory_state";
            if (request.Type == "get_factory_robot") return reply.Type == "factory_robot";
            if (request.Type == "get_factory_events") return reply.Type == "factory_events";
            if (request.Type == "get_warehouse_state") return reply.Type == "warehouse_state";
            if (request.Type == "get_warehouse_robot") return reply.Type == "warehouse_robot";
            if (request.Type == "get_warehouse_events") return reply.Type == "warehouse_events";
            if (request.Type == "get_layout") return reply.Type == "layout_state";
            if (request.Type == "get_path") return reply.Type == "path";
            if (request.Type == "validate_goal") return reply.Type == "goal_validation";
            if (request.Type == "get_traffic") return reply.Type == "traffic";
            if (request.Type == "get_traffic_geometry") return reply.Type == "traffic_geometry";
            if (request.Type == "get_traffic_state") return reply.Type == "traffic_state";
            if (request.Type == "get_traffic_corridor") return reply.Type == "traffic_corridor";
            return reply.Type == "command_state" && reply.Command != null && reply.Command.CommandId == request.CommandId;
        }
        // Kết hợp quyền server với độ mới state, hạn lease, thao tác đang chờ và khóa đối chiếu tại client.
        // Giao diện chỉ bật nút khi toàn bộ điều kiện phù hợp; các mảng/pose được sao chép để tránh sửa Session.
        private ControlSnapshot MakeSnapshot(Session current, bool running)
        {
            if (current == null) return new ControlSnapshot { State = "unknown", Owner = "unknown", Reason = "not_connected", Robots = new RobotInfo[0], Path = new PathPoint[0], PathState = "missing" };
            var state = current.State;
            bool layoutMatch = expectedLayout == null || (current.Layout != null && current.Layout.Ready &&
                Milliseconds(current.LayoutAt) < 3000 && expectedLayout.Matches(current.Layout));
            bool fresh = running && state != null && Milliseconds(current.StateAt) < FreshMilliseconds;
            double leaseRemaining = current.LeaseMilliseconds - Milliseconds(current.LeaseAt);
            bool lease = fresh && current.LeaseId != null && leaseRemaining > RequestTimeout + 150;
            bool idleLocal = !current.MutationBusy && current.ReadinessNotBefore == 0;
            bool noPendingPoseOrGoal = current.PendingNavigationId == null && current.PendingPoseId == null;
            string reason = !running ? "not_connected" : !fresh ? "control_state_stale" : current.MutationBusy ? "awaiting_ack" :
                current.ReadinessNotBefore != 0 ? "synchronizing" : !lease ? (current.LeaseId == null || leaseRemaining <= 0 ? "lease_expired" : "lease_renewing") : !noPendingPoseOrGoal && state.CanNavigate ? "awaiting_command_reconciliation" : state.Reason;
            if (!layoutMatch) reason = current.Layout == null ? "layout_unavailable" :
                !current.Layout.Ready ? "layout_source_unavailable" : "layout_mismatch";
            // Tuổi đường hiện tại = tuổi server báo lúc nhận + thời gian đơn điệu đã trôi ở WinForms.
            // Đường fresh thành stale khi state hết mới hoặc tuổi đường đạt 5 giây (đồng bộ PathCache ở ROS).
            double? pathAge = current.PathAge.HasValue ? current.PathAge + Milliseconds(current.PathAt) : null;
            string pathState = current.PathState == "fresh" && (!fresh || !pathAge.HasValue || pathAge.Value >= 5000) ? "stale" : current.PathState;
            double? confirmationAge = current.PathConfirmationAge.HasValue ?
                current.PathConfirmationAge + Milliseconds(current.PathAt) : null;
            string confirmation = current.PathConfirmationState;
            // Xác nhận cũng phải mới; UDP còn trả lời không tự làm sống lại tuyến cũ.
            if (confirmation != null && (!fresh || !confirmationAge.HasValue || confirmationAge.Value >= 5000))
                confirmation = "unconfirmed";
            var traffic = ControlWire.Copy(current.Traffic);
            if (traffic != null)
            {
                traffic.AgeMilliseconds = Milliseconds(current.TrafficAt);
                // Ngưỡng traffic là 3 giây, tách biệt ngưỡng state 2 giây và thời hạn lease.
                traffic.IsFresh = running && traffic.SourceFresh && traffic.AgeMilliseconds < 3000;
            }
            else traffic = new TrafficSnapshot { Available = false, State = "unknown",
                Reason = current.TrafficUnsupported ? "unsupported_type" : "traffic_unavailable", Owned = new string[0], Zones = new TrafficZone[0] };
            return new ControlSnapshot { Layout = current.Layout == null ? null : current.Layout.Copy(), LayoutMatches = layoutMatch, SessionId = current.Id, IsRunning = running, IsFresh = fresh, RobotId = current.RobotId, BridgeId = current.BridgeId,
                CanNavigate = layoutMatch && lease && idleLocal && noPendingPoseOrGoal && state.CanNavigate,
                CanCancel = lease && !current.MutationBusy && state.CanCancel && state.Owner == "self" && state.ActiveCommandId != null,
                CanInitialize = layoutMatch && lease && idleLocal && noPendingPoseOrGoal && state.CanInitialize,
                State = state == null ? "unknown" : state.State, Owner = state == null ? "unknown" : state.Owner, Reason = reason,
                ActiveCommandId = state == null ? null : state.ActiveCommandId, LastCommandId = state == null ? null : state.LastCommandId,
                GoalId = state == null ? null : state.GoalId, Target = state == null ? null : ControlWire.Copy(state.Target),
                Feedback = !fresh || state.Feedback == null ? null : new ControlFeedback { Distance = state.Feedback.Distance, Elapsed = state.Feedback.Elapsed,
                    Eta = state.Feedback.Eta, Recoveries = state.Feedback.Recoveries },
                Robots = current.Robots.Select(r => new RobotInfo { Id = r.Id, Name = r.Name, Namespace = r.Namespace, BaseFrame = r.BaseFrame, Enabled = r.Enabled }).ToArray(),
                Path = current.Path.Select(p => new PathPoint { X = p.X, Y = p.Y }).ToArray(), PathId = current.PathId, PathState = pathState,
                PathAgeMilliseconds = pathAge, PathConfirmationState = confirmation,
                PathConfirmationAgeMilliseconds = confirmationAge, SentCount = current.Sent, ReceivedCount = current.Received, TimeoutCount = current.TimedOut,
                RetryCount = current.Retried, PendingCount = current.Pending.Count, LastRttMilliseconds = current.Rtt, ReceivedUtc = current.StateUtc, Traffic = traffic };
        }
        // Xóa cả hình học và metadata tuổi/ID để không vẽ đường cho một goal đã mất hiệu lực.
        private static void ClearPath(Session current)
        { current.Path = new PathPoint[0]; current.PathId = null; current.PathState = "missing"; current.PathAge = null;
          current.PathConfirmationState = null; current.PathConfirmationAge = null; current.PathAt = 0; }
        private static void UpdatePathMetadata(Session current, PathPage page)
        {
            current.PathState = page.State; current.PathAge = page.AgeMilliseconds;
            current.PathConfirmationState = page.ConfirmationState;
            current.PathConfirmationAge = page.ConfirmationAgeMilliseconds;
            current.PathAt = Stopwatch.GetTimestamp();
        }
        // Hai hàng rào độc lập: đúng phiên socket WinForms và đúng epoch bridge ROS đã đồng bộ.
        private void EnsureCurrent(Session current)
        { if (!ReferenceEquals(session, current)) throw new OperationCanceledException("Phiên điều khiển đã đóng."); }
        private void EnsureEpoch(Session current, string bridge)
        { EnsureCurrent(current); if (bridge != current.BridgeId) throw new OperationCanceledException("Phản hồi thuộc phiên bridge cũ."); }
        private static bool Expected(Exception error)
        { return error is TimeoutException || error is SocketException || error is ObjectDisposedException || error is OperationCanceledException || error is ProtocolError || error is InvalidOperationException; }
        // Stopwatch tính timeout/lease bằng đồng hồ đơn điệu; UTC và đồng hồ mô phỏng không dùng cho quyền gửi.
        private static double Milliseconds(long at) { return (Stopwatch.GetTimestamp() - at) * 1000.0 / Stopwatch.Frequency; }
        private static bool Due(long at, int milliseconds) { return at == 0 || Milliseconds(at) >= milliseconds; }
        private static double NormalizeYaw(double value) { return Math.Atan2(Math.Sin(value), Math.Cos(value)); }
        private static bool TerminalState(string state) { return state == "succeeded" || state == "canceled" || state == "aborted" || state == "rejected"; }
        // Thứ hạng tiến trình phục vụ lọc gói đảo thứ tự, không phải số đo thời gian của action ROS.
        private static int Rank(string state)
        { return state == "unknown" ? 0 : state == "received" ? 1 : state == "accepted" ? 2 : state == "executing" ? 3 : state == "canceling" ? 4 : 5; }
        // Sự kiện được phát ngoài gate; subscriber WinForms tự đưa việc cập nhật control về luồng UI.
        private void PublishUpdated(Session current)
        {
            lock (gate) { if (!ReferenceEquals(lastSession, current)) return; }
            var handler = Updated; if (handler != null) handler(this, EventArgs.Empty);
        }
        private void PublishCommand(Session current, ControlCommand command)
        {
            lock (gate) { if (!ReferenceEquals(session, current)) return; }
            var handler = CommandChanged;
            if (handler != null) handler(this, new ControlCommandEventArgs { Command = ControlWire.Copy(command), SessionId = current.Id });
        }
        private void PublishLog(Session current, string direction, string message)
        {
            lock (gate) { if (!ReferenceEquals(lastSession, current)) return; }
            var handler = Log; if (handler != null) handler(this, new ControlLogEventArgs { Direction = direction, Message = message, SessionId = current.Id });
        }
        // Gộp lỗi lặp trong khoảng 1 giây để vòng polling không làm ngập nhật ký khi mất mạng.
        private void Noise(Session current, string direction, string message)
        {
            lock (gate) { if (!ReferenceEquals(session, current) || !Due(current.LastNoiseAt, 1000)) return; current.LastNoiseAt = Stopwatch.GetTimestamp(); }
            PublishLog(current, direction, message);
        }
        // Chỉ đóng phiên mạng, hủy tác vụ chờ và bỏ lease tại client; hủy action ROS cần lệnh cancel riêng.
        public void Stop()
        {
            Session current;
            lock (gate)
            {
                current = session; if (current == null) return;
                session = null;
                current.Cancellation.Cancel(); current.Socket.Close();
                foreach (var pending in current.Pending.Values) pending.Completion.TrySetCanceled();
                current.Pending.Clear(); current.LeaseId = null;
            }
            PublishLog(current, "INFO", "Đã đóng kênh UDP. Nav2 tiếp tục goal đã nhận; mở lại để đối chiếu trạng thái.");
            PublishUpdated(current);
        }
        // Đánh dấu client đã giải phóng để Start không mở lại, rồi dừng phiên theo cùng quy trình Stop.
        public void Dispose()
        { lock (gate) { if (disposed) return; disposed = true; } Stop(); }
        // Lưu UUID dưới LocalApplicationData để mỗi lần khởi động vẫn là cùng client phía bridge.
        // CreateNew tránh ghi đè nếu hai tiến trình tạo ID đồng thời; tiến trình thua đọc lại ID đã có.
        private static string LoadDefaultClientId()
        {
            string directory = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "SCADA_AMR");
            Directory.CreateDirectory(directory);
            string path = Path.Combine(directory, "control-client-id.txt");
            if (File.Exists(path))
            { string existing = File.ReadAllText(path).Trim(); StrictJson.HexId(existing, "persistent_client_id", false); return existing; }
            string created = Guid.NewGuid().ToString("N");
            try
            {
                using (var stream = new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None))
                using (var writer = new StreamWriter(stream, new UTF8Encoding(false))) writer.Write(created);
            }
            catch (IOException) { if (File.Exists(path)) { string existing = File.ReadAllText(path).Trim(); StrictJson.HexId(existing, "persistent_client_id", false); return existing; } throw; }
            return created;
        }
        #endregion

    }

}
