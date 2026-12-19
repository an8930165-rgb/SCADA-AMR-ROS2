// 13 · Nhận dữ liệu thời gian thực
// UdpTestClient giữ tên cũ để tương thích. Lớp này hỏi/nhận telemetry, kiểm tra phiên và tuổi dữ liệu rồi phát sự kiện cập nhật.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using SCADA_AMR.Models;

namespace SCADA_AMR.Networking
{
    #region ClientSnapshot · dữ liệu hoặc chức năng chuyên biệt
    // Ảnh chụp trạng thái kênh UDP để giao diện đọc bộ đếm, RTT và tình trạng kết nối.
    // SessionId phân biệt mỗi lần mở socket; Revision phân biệt các lần cập nhật trong ứng dụng.
    public sealed class ClientSnapshot
    {
        public long SessionId { get; internal set; }
        public long Revision { get; internal set; }
        public bool IsRunning { get; internal set; }
        public bool IsMonitoring { get; internal set; }
        public string Status { get; internal set; }
        public int LocalPort { get; internal set; }
        public int PendingCount { get; internal set; }
        public long SentCount { get; internal set; }
        public long ReceivedCount { get; internal set; }
        public long TimeoutCount { get; internal set; }
        public double? LastRttMilliseconds { get; internal set; }
        public long TelemetryRequestCount { get; internal set; }
        public long TelemetryCount { get; internal set; }
        public long TelemetryTimeoutCount { get; internal set; }
        public long TelemetryRejectedCount { get; internal set; }
        public int TelemetryPendingCount { get; internal set; }
    }
    #endregion

    #region TelemetrySnapshot · dữ liệu hoặc chức năng chuyên biệt
    // Bao dữ liệu telemetry kèm thời điểm nhận tại WinForms, tách khỏi tuổi nguồn do ROS báo.
    // Chỉ coi dữ liệu còn mới khi chính phiên đã nhận gói vẫn chạy và chưa quá 2 giây.
    public sealed class TelemetrySnapshot
    {
        public TelemetryPacket Packet { get; internal set; }
        public long SessionId { get; internal set; }
        public DateTime? ReceivedUtc { get; internal set; }
        internal long ReceivedAt;
        internal Func<bool> IsSessionRunning;
        public double? AgeMilliseconds { get { return ReceivedUtc.HasValue ? (double?)UdpTestClient.ElapsedMilliseconds(ReceivedAt) : null; } }
        public bool IsFresh { get { return IsSessionRunning != null && IsSessionRunning() && Packet != null && AgeMilliseconds <= UdpTestClient.ResponseTimeoutMilliseconds; } }
    }
    #endregion

    #region TelemetryReceivedEventArgs · dữ liệu hoặc chức năng chuyên biệt
    // EventArgs mang ảnh chụp sang bên đăng ký sự kiện; giao diện tự chuyển về luồng UI khi cần.
    public sealed class TelemetryReceivedEventArgs : EventArgs
    {
        public TelemetrySnapshot Snapshot { get; private set; }
        internal TelemetryReceivedEventArgs(TelemetrySnapshot snapshot) { Snapshot = snapshot; }
    }
    #endregion

    #region UdpClientUpdateEventArgs · dữ liệu hoặc chức năng chuyên biệt
    // Ghép trạng thái kết nối với hướng TX/RX/INFO và nội dung nhật ký của cùng lần cập nhật.
    public sealed class UdpClientUpdateEventArgs : EventArgs
    {
        public ClientSnapshot Snapshot { get; private set; }
        public string Direction { get; private set; }
        public string Message { get; private set; }
        internal UdpClientUpdateEventArgs(ClientSnapshot snapshot, string direction, string message)
        { Snapshot = snapshot; Direction = direction; Message = message; }
    }
    #endregion

    #region UdpTestClient · dữ liệu hoặc chức năng chuyên biệt

    // Client giao thức v1 chỉ lấy telemetry; không phát lệnh chuyển động hoặc PING.
    // gate bảo vệ trạng thái dùng chung giữa timer, luồng nhận UDP và thao tác từ giao diện.
    // Client chủ động hỏi theo chu kỳ; bridge trả telemetry cho địa chỉ/cổng đã gửi yêu cầu.
    // Vì vậy SCADA vẫn giám sát được mà không cần gateway biết trước cổng nhận trên Windows.
    public sealed class UdpTestClient : IDisposable
    {
        public const int ResponseTimeoutMilliseconds = 2000;
        public const int MaximumPendingRequests = 16;
        public const int TelemetryPollMilliseconds = ScadaRefreshRates.TelemetryMilliseconds;
        // Chỉ các lần hỏi tự động bị giới hạn 4 gói đang chờ; thao tác thủ công vẫn có giới hạn riêng.
        private const int MaximumAutomaticTelemetryPending = 4;
        private readonly object gate = new object();
        private Session session;
        private long sessionNumber, revision;
        private bool disposed;
        private ClientSnapshot snapshot = new ClientSnapshot { Status = "Chưa chạy" };
        private TelemetryPacket lastTelemetry;
        private DateTime? lastTelemetryUtc;
        private long lastTelemetryAt, lastTelemetrySession;
        // Mỗi request_id lưu mốc Stopwatch để tính RTT/timeout và thứ tự gửi để lọc gói đảo thứ tự.
        private sealed class PendingRequest
        {
            internal long SentAt, Order;
        }
        // Gom socket, timer và số liệu riêng của một lần Start; callback cũ không được sửa phiên mới.
        // bridge_id là phiên chạy của ROS bridge, còn Sequence là thứ tự telemetry trong phiên bridge đó.
        private sealed class Session
        {
            internal long Id;
            internal UdpClient Socket;
            internal Timer Timer;
            internal bool Monitoring;
            internal readonly Dictionary<string, PendingRequest> Pending = new Dictionary<string, PendingRequest>();
            internal readonly HashSet<string> RetiredBridges = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            internal string BridgeId, RobotId;
            internal long Sequence, LastTelemetryOrder, RequestOrder;
            internal int LocalPort;
            internal long LastReplyAt;
            internal long TelemetrySent, TelemetryReceived, TelemetryTimedOut, TelemetryRejected;
            internal long LastPollAt;
            internal double? LastRtt;
            internal string Status;
        }
        public event EventHandler<UdpClientUpdateEventArgs> Updated;
        public event EventHandler<TelemetryReceivedEventArgs> TelemetryReceived;
        public ClientSnapshot Snapshot { get { lock (gate) return snapshot; } }
        public bool MonitorEnabled { get { lock (gate) return session != null && session.Monitoring; } }
        public TelemetrySnapshot Telemetry { get { lock (gate) return MakeTelemetrySnapshot(); } }

        // Mở socket ở cổng tạm do hệ điều hành chọn; Connect UDP cố định đầu xa cho gửi/nhận.
        // Việc mở socket chưa chứng minh ROS đang trả lời, vì UDP không có bắt tay thiết lập kết nối.
        public void Start(string serverIpv4, int port) { Start(serverIpv4, port, true); }
        public void Start(string serverIpv4, int port, bool monitoring, string robotId = "robot_1")
        {
            IPAddress address;
            if (!IPAddress.TryParse(serverIpv4, out address) || address.AddressFamily != AddressFamily.InterNetwork ||
                address.Equals(IPAddress.Any) || address.Equals(IPAddress.Broadcast) || address.GetAddressBytes()[0] >= 224)
                throw new ArgumentException("Nhập địa chỉ IPv4 của máy chạy ROS (ví dụ 172.25.78.127).");
            if (port < 1 || port > 65535) throw new ArgumentOutOfRangeException("port");
            // Dùng cùng bộ kiểm tra gói tin để xác nhận robot_id trước khi tạo tài nguyên mạng.
            UdpPacket.CreateTelemetryRequest(robotId).Serialize();
            UdpClientUpdateEventArgs update;
            Session current;
            lock (gate)
            {
                if (disposed) throw new ObjectDisposedException("UdpTestClient");
                if (session != null) throw new InvalidOperationException("Hãy dừng phiên hiện tại trước khi bắt đầu lại.");
                var socket = new UdpClient(new IPEndPoint(IPAddress.Any, 0));
                try { socket.Connect(new IPEndPoint(address, port)); }
                catch { socket.Close(); throw; }
                current = new Session { Id = ++sessionNumber, Socket = socket, Monitoring = monitoring, RobotId = robotId,
                    LocalPort = ((IPEndPoint)socket.Client.LocalEndPoint).Port, Status = "Đã mở socket; chưa kiểm chứng phản hồi" };
                session = current;
                current.Timer = new Timer(CheckTimeoutsAndPoll, current, 100, 100);
                update = MakeUpdate(current, "INFO", "Mở UDP tại cổng " + current.LocalPort + "; phía ROS " + address + ":" + port +
                    ". Telemetry 1 Hz; phản hồi hợp lệ xác nhận liên lạc.");
            }
            Publish(update);
            _ = ReceiveLoopAsync(current);
        }
        public Task<string> RequestTelemetryAsync() { return SendRequestAsync(null); }
        // Đăng ký yêu cầu chờ trước khi gửi để vẫn ghép được phản hồi đến rất nhanh.
        // Giới hạn 16 yêu cầu giữ bộ nhớ hữu hạn khi máy ROS mất liên lạc.
        private async Task<string> SendRequestAsync(Session expected)
        {
            Session current;
            UdpPacket packet;
            byte[] data;
            Task<int> sendTask;
            UdpClientUpdateEventArgs update = null;
            lock (gate)
            {
                current = session;
                if (current == null || (expected != null && !ReferenceEquals(current, expected)))
                    throw new InvalidOperationException("Phiên UDP không còn hoạt động.");
                packet = UdpPacket.CreateTelemetryRequest(current.RobotId);
                data = packet.Serialize();
                if (current.Pending.Count >= MaximumPendingRequests)
                    throw new InvalidOperationException("Đang chờ quá nhiều phản hồi; hãy đợi timeout.");
                // Thứ tự gửi chỉ tăng trong phiên hiện tại; request_id mới nhận diện chính xác một lần hỏi.
                current.Pending.Add(packet.RequestId, new PendingRequest { SentAt = Stopwatch.GetTimestamp(), Order = ++current.RequestOrder });
                try { sendTask = current.Socket.SendAsync(data, data.Length); }
                catch { current.Pending.Remove(packet.RequestId); throw; }
                current.TelemetrySent++; MakeSnapshot(current);
            }
            Publish(update);
            // Chờ I/O ngoài khóa; nếu gửi thất bại thì bỏ yêu cầu và hoàn lại bộ đếm của phiên còn chạy.
            try { await sendTask.ConfigureAwait(false); }
            catch (Exception error)
            {
                UdpClientUpdateEventArgs failure = null;
                lock (gate)
                {
                    if (ReferenceEquals(session, current))
                    {
                        current.Pending.Remove(packet.RequestId);
                        current.TelemetrySent--;
                        current.Status = "Lỗi gửi UDP";
                        failure = MakeUpdate(current, "ERROR", error.Message);
                    }
                }
                Publish(failure);
                throw;
            }
            return packet.RequestId;
        }
        // Vòng nhận chạy bất đồng bộ cho từng phiên. Đóng socket kết thúc ReceiveAsync đang chờ.
        // Gói nhận phải qua kiểm tra JSON và cấu trúc telemetry trước khi chạm vào trạng thái ứng dụng.
        private async Task ReceiveLoopAsync(Session current)
        {
            while (true)
            {
                UdpReceiveResult result;
                try { result = await current.Socket.ReceiveAsync().ConfigureAwait(false); }
                catch (ObjectDisposedException) { return; }
                catch (SocketException error)
                {
                    UdpClientUpdateEventArgs update;
                    lock (gate)
                    {
                        if (!ReferenceEquals(session, current)) return;
                        update = MakeUpdate(current, "ERROR", "Nhận UDP: " + error.Message);
                    }
                    Publish(update);
                    // ROS tạm tắt có thể gây lỗi socket; đợi ngắn rồi tiếp tục nhận để tự phục hồi.
                    // ICMP port-unreachable on Windows must not prevent recovery when ROS returns.
                    await Task.Delay(100).ConfigureAwait(false);
                    continue;
                }
                UdpPacket packet = null;
                TelemetryPacket telemetry = null;
                string invalid = null;
                try
                {
                    // Kiểm tra byte UTF-8, giới hạn kích thước, khóa trùng và kiểu token trước khi lấy giá trị.
                    var json = StrictJson.Parse(result.Buffer);
                    packet = UdpPacket.FromJson(json);
                    if (packet.Type == "telemetry") telemetry = TelemetryPacket.FromJson(json);
                }
                catch (Exception error) when (error is System.Runtime.Serialization.SerializationException ||
                    error is System.Xml.XmlException || error is DecoderFallbackException || error is ArgumentException)
                { invalid = error.Message; }
                UdpClientUpdateEventArgs receivedUpdate = null;
                TelemetryReceivedEventArgs telemetryUpdate = null;
                lock (gate)
                {
                    // Callback của phiên cũ có thể hoàn tất sau Stop/Start; bỏ nó để không ghi đè phiên mới.
                    if (!ReferenceEquals(session, current)) return;
                    if (invalid != null)
                    {
                        current.TelemetryRejected++;
                        receivedUpdate = MakeUpdate(current, "IGNORE", "Bỏ bản tin không hợp lệ: " + invalid);
                    }
                    else if (packet.RobotId != current.RobotId || packet.Type != "telemetry")
                        receivedUpdate = MakeUpdate(current, "IGNORE", "Bỏ loại bản tin phản hồi không hợp lệ: " + packet.Type + ".");
                    else
                    {
                        PendingRequest pending;
                        // Chỉ chấp nhận đúng request_id còn chờ và đúng loại phản hồi; gói lặp/đến muộn bị bỏ.
                        if (!current.Pending.TryGetValue(packet.RequestId, out pending))
                        {
                            current.TelemetryRejected++; MakeSnapshot(current);
                        }
                        else
                        {
                            current.Pending.Remove(packet.RequestId);
                            double elapsed = ElapsedMilliseconds(pending.SentAt);
                            if (elapsed >= ResponseTimeoutMilliseconds)
                            {
                                current.TelemetryTimedOut++; MakeSnapshot(current);
                            }
                            else
                            {
                                // Hai lớp chống đảo thứ tự: Order theo lần hỏi của WinForms và seq theo ROS bridge.
                                // Khi bridge khởi động lại, lưu bridge cũ vào RetiredBridges để gói trễ không hồi phục nó.
                                bool sameBridge = String.Equals(current.BridgeId, telemetry.BridgeId, StringComparison.OrdinalIgnoreCase);
                                if (pending.Order <= current.LastTelemetryOrder || current.RetiredBridges.Contains(telemetry.BridgeId) ||
                                    (sameBridge && telemetry.Sequence <= current.Sequence))
                                    current.TelemetryRejected++;
                                else
                                {
                                    if (!sameBridge && current.BridgeId != null) current.RetiredBridges.Add(current.BridgeId);
                                    current.BridgeId = telemetry.BridgeId;
                                    current.Sequence = telemetry.Sequence;
                                    current.LastTelemetryOrder = pending.Order;
                                    current.TelemetryReceived++; current.LastRtt = elapsed;
                                    current.LastReplyAt = Stopwatch.GetTimestamp(); current.Status = "Có phản hồi hợp lệ";
                                    lastTelemetry = telemetry;
                                    // UTC phục vụ hiển thị/nhật ký; Stopwatch đo thời gian trôi để không bị đổi giờ hệ thống.
                                    lastTelemetryUtc = DateTime.UtcNow;
                                    lastTelemetryAt = Stopwatch.GetTimestamp();
                                    lastTelemetrySession = current.Id;
                                    telemetryUpdate = new TelemetryReceivedEventArgs(MakeTelemetrySnapshot());
                                }
                                MakeSnapshot(current);
                            }
                        }
                    }
                }
                // Phát sự kiện sau khi nhả gate để mã giao diện không giữ khóa mạng trong lúc xử lý.
                Publish(receivedUpdate);
                if (telemetryUpdate != null)
                {
                    lock (gate) { if (!ReferenceEquals(session, current)) return; }
                    var handler = TelemetryReceived;
                    if (handler != null) handler(this, telemetryUpdate);
                }
            }
        }
        // Đồng hồ đơn điệu quy đổi tick thành mili giây; tuổi dữ liệu không dùng thời gian mô phỏng ROS.
        internal static double ElapsedMilliseconds(long started) { return (Stopwatch.GetTimestamp() - started) * 1000.0 / Stopwatch.Frequency; }
        // Timer 100 ms dọn yêu cầu quá hạn; telemetry chỉ được hỏi mỗi giây.
        // Chụp danh sách khóa trước khi xóa để không thay đổi Dictionary ngay trong lúc duyệt.
        private void CheckTimeoutsAndPoll(object state)
        {
            var current = (Session)state;
            var updates = new List<UdpClientUpdateEventArgs>();
            bool poll = false;
            lock (gate)
            {
                if (!ReferenceEquals(session, current)) return;
                foreach (var id in current.Pending.Where(p => ElapsedMilliseconds(p.Value.SentAt) >= ResponseTimeoutMilliseconds).Select(p => p.Key).ToArray())
                {
                    var pending = current.Pending[id];
                    current.Pending.Remove(id);
                    current.TelemetryTimedOut++;
                    if (pending.SentAt >= current.LastReplyAt) current.Status = "Quá hạn dữ liệu";
                }
                if (current.Monitoring)
                {
                    if ((current.LastPollAt == 0 || ElapsedMilliseconds(current.LastPollAt) >= TelemetryPollMilliseconds - 5) &&
                        current.Pending.Count < MaximumAutomaticTelemetryPending)
                    { current.LastPollAt = Stopwatch.GetTimestamp(); poll = true; }
                }
                MakeSnapshot(current);
            }
            foreach (var update in updates) Publish(update);
            if (poll) _ = PollSafelyAsync(current);
        }
        // Lỗi mạng hoặc phiên vừa đóng là tình huống dự kiến của giám sát; lần timer sau sẽ thử tiếp.
        private async Task PollSafelyAsync(Session current)
        {
            try { await SendRequestAsync(current).ConfigureAwait(false); }
            catch (ObjectDisposedException) { }
            catch (InvalidOperationException) { }
            catch (SocketException) { }
        }
        // Hàm kiểm tra phiên đóng trên SessionId của gói, để dữ liệu cũ tự mất IsFresh sau khi kết nối lại.
        private TelemetrySnapshot MakeTelemetrySnapshot()
        {
            long packetSession = lastTelemetrySession;
            return new TelemetrySnapshot { Packet = lastTelemetry, SessionId = packetSession,
                ReceivedUtc = lastTelemetryUtc, ReceivedAt = lastTelemetryAt,
                IsSessionRunning = () => { lock (gate) return session != null && packetSession == session.Id; } };
        }
        // Ảnh chụp kết nối dùng bộ đếm telemetry; không cần bản tin thử mạng riêng.
        private ClientSnapshot MakeSnapshot(Session current, bool running = true)
        {
            snapshot = new ClientSnapshot
            {
                SessionId = current.Id, Revision = ++revision, IsRunning = running, IsMonitoring = running && current.Monitoring,
                Status = current.Status, LocalPort = current.LocalPort, PendingCount = current.Pending.Count,
                SentCount = current.TelemetrySent, ReceivedCount = current.TelemetryReceived, TimeoutCount = current.TelemetryTimedOut, LastRttMilliseconds = current.LastRtt,
                TelemetryRequestCount = current.TelemetrySent, TelemetryCount = current.TelemetryReceived,
                TelemetryTimeoutCount = current.TelemetryTimedOut, TelemetryRejectedCount = current.TelemetryRejected,
                TelemetryPendingCount = current.Pending.Count
            };
            return snapshot;
        }
        private UdpClientUpdateEventArgs MakeUpdate(Session current, string direction, string message, bool running = true)
        { return new UdpClientUpdateEventArgs(MakeSnapshot(current, running), direction, message); }
        // Lọc sự kiện của phiên đã bị thay thế trước khi gọi subscriber bên ngoài khóa.
        private void Publish(UdpClientUpdateEventArgs update)
        {
            if (update == null) return;
            lock (gate)
            {
                if (snapshot.SessionId != update.Snapshot.SessionId ||
                    (update.Snapshot.IsRunning && session == null)) return;
            }
            var handler = Updated;
            if (handler != null) handler(this, update);
        }
        // Dừng timer, đóng socket và bỏ hàng đợi cục bộ; robot vẫn thực hiện công việc ROS đã nhận.
        // Xóa mẫu hiển thị của phiên đã đóng; mất gói khi vẫn kết nối mới là dữ liệu cũ.
        public void Stop()
        {
            UdpClientUpdateEventArgs update;
            lock (gate)
            {
                var current = session;
                if (current == null) return;
                session = null;
                lastTelemetry = null; lastTelemetryUtc = null;
                lastTelemetryAt = lastTelemetrySession = 0;
                current.Timer.Dispose();
                current.Socket.Close();
                int cancelled = current.Pending.Count;
                current.Pending.Clear();
                current.Status = "Đã dừng nhận dữ liệu";
                update = MakeUpdate(current, "INFO", "Đã đóng socket; hủy chờ " + cancelled + " yêu cầu. Robot không bị dừng bởi thao tác này.", false);
            }
            Publish(update);
        }
        // Giải phóng có thể gọi nhiều lần; cờ disposed ngăn mở lại client sau khi đã hủy tài nguyên.
        public void Dispose()
        {
            lock (gate) { if (disposed) return; disposed = true; }
            Stop();
        }
    }
    #endregion

}
