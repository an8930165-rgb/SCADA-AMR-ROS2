// 12 · Kết nối đội robot
// Một client telemetry/control cho từng robot; cache hình học vùng quyền và các chu kỳ cập nhật dùng chung. Không cố định số robot bằng số thẻ UI.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Linq;
using SCADA_AMR.Models;
using System.Threading.Tasks;

namespace SCADA_AMR.Networking
{
    #region ScadaRefreshRates · dữ liệu hoặc chức năng chuyên biệt
    public static class ScadaRefreshRates
    {
        public const int TelemetryMilliseconds = 1000;
        public const int PathMilliseconds = 1000;
        public const int TrafficMilliseconds = 1000;
        public const int InventoryMilliseconds = 1000;
        public const int DataViewMilliseconds = 1000;
        // Giữ kiểm tra quyền/lease 2 Hz, không giảm theo nhịp hiển thị robot.
        public const int ControlStateMilliseconds = 500;
        // Timer này kiểm tra độ mới và nút điều khiển; không gửi telemetry 10 Hz.
        public const int UiHealthMilliseconds = 100;
    }
    #endregion

    #region RobotConnection · dữ liệu hoặc chức năng chuyên biệt
    // Reuse the validated v1/v2 clients; each robot keeps its own pending requests,
    // lease, sequence, command reconciliation and path assembler.
    // Một robot có hai client UDP: Telemetry dùng v1, Control dùng v2; các gói đều có robot_id.
    // Mỗi client tự giữ yêu cầu chờ, sequence và trạng thái phiên để không ghép nhầm robot.
    public sealed class RobotConnection : IDisposable
    {
        public string RobotId { get; internal set; }
        public UdpTestClient Telemetry { get; internal set; }
        public UdpControlClient Control { get; internal set; }
        public void Dispose() { Telemetry.Dispose(); if (Control != null) Control.Dispose(); }
    }
    #endregion

    #region FleetTelemetryEventArgs · dữ liệu hoặc chức năng chuyên biệt

    // Sự kiện đính kèm RobotConnection để form biết mẫu mới thuộc robot nào trong toàn đội.
    public sealed class FleetTelemetryEventArgs : EventArgs
    {
        public RobotConnection Robot { get; internal set; }
        public TelemetrySnapshot Snapshot { get; internal set; }
    }
    #endregion

    #region UdpFleetClient · dữ liệu hoặc chức năng chuyên biệt

    // Đây là lớp quản lý kết nối C#, không phải node ROS hay bộ tính toán điều phối giao thông.
    public sealed class UdpFleetClient : IDisposable
    {
        // lock(gate) bảo vệ bảng robot khi callback mạng và thao tác người dùng chạy trên các luồng khác nhau.
        private readonly object gate = new object();
        private readonly Dictionary<string, RobotConnection> robots = new Dictionary<string, RobotConnection>(StringComparer.Ordinal);
        private readonly string clientId;
        private readonly TrafficGeometryCache trafficGeometry = new TrafficGeometryCache();
        private RobotInfo[] catalog = new RobotInfo[0];
        private string host;
        private int port;
        private bool running, monitoring, disposed;
        private LayoutInfo expectedLayout;
        public void SetExpectedLayout(LayoutInfo value)
        {
            lock (gate)
            {
                expectedLayout = value == null ? null : value.Copy();
                foreach (var robot in robots.Values) if (robot.Control != null) robot.Control.SetExpectedLayout(expectedLayout);
            }
        }
        public event EventHandler Updated;
        public event EventHandler<UdpClientUpdateEventArgs> NetworkUpdated;
        public event EventHandler<FleetTelemetryEventArgs> TelemetryReceived;
        public event EventHandler<ControlCommandEventArgs> CommandChanged;
        public event EventHandler<ControlLogEventArgs> Log;
        public bool IsRunning { get { lock (gate) return running; } }
        public RobotConnection[] Connections { get { lock (gate) return robots.Values.ToArray(); } }
        public RobotInfo[] Catalog { get { lock (gate) return catalog.ToArray(); } }

        public UdpFleetClient(string identity, UdpTestClient bootstrapTelemetry = null)
        {
            clientId = identity;
            // Dùng robot_1 để hỏi danh mục ban đầu; khi ROS trả get_robots sẽ tạo các kênh còn lại.
            AddRobot("robot_1", bootstrapTelemetry);
        }

        public RobotConnection GetRobot(string id)
        {
            lock (gate) { RobotConnection robot; return robots.TryGetValue(id, out robot) ? robot : null; }
        }

        // Tạo client một lần cho mỗi ID rồi chuyển tiếp sự kiện; các client vẫn nhận biết nguồn robot.
        private RobotConnection AddRobot(string id, UdpTestClient telemetry = null)
        {
            UdpPacket.CreateTelemetryRequest(id).Serialize();
            var robot = new RobotConnection { RobotId = id, Telemetry = telemetry ?? new UdpTestClient(),
                Control = clientId == null ? null : new UdpControlClient(clientId, trafficGeometry) };
            robots.Add(id, robot);
            if (robot.Control != null) robot.Control.SetExpectedLayout(expectedLayout);
            robot.Telemetry.Updated += (s, e) => { var handler = NetworkUpdated; if (handler != null) handler(robot, e); RaiseUpdated(); };
            robot.Telemetry.TelemetryReceived += (s, e) =>
            { var handler = TelemetryReceived; if (handler != null) handler(this, new FleetTelemetryEventArgs { Robot = robot, Snapshot = e.Snapshot }); };
            if (robot.Control != null)
            {
                robot.Control.Updated += (s, e) =>
                {
                    var state = robot.Control.Snapshot;
                    if (state.IsRunning && state.Robots.Length > 0) Discover(state.Robots);
                    RaiseUpdated();
                };
                robot.Control.CommandChanged += (s, e) => { var handler = CommandChanged; if (handler != null) handler(s, e); };
                robot.Control.Log += (s, e) => { var handler = Log; if (handler != null) handler(s, e); };
            }
            return robot;
        }

        // Đồng bộ catalog ROS: robot enabled được mở kênh, robot bị bỏ hoặc disable được ngừng kênh.
        // Sao chép danh sách trong khóa rồi Start/Stop bên ngoài để giảm thời gian giữ khóa.
        private void Discover(RobotInfo[] discovered)
        {
            RobotConnection[] start, stop;
            lock (gate)
            {
                if (!running || disposed) return;
                string old = String.Join("|", catalog.Select(r => r.Id + ":" + r.Enabled));
                string next = String.Join("|", discovered.Select(r => r.Id + ":" + r.Enabled));
                if (old == next) { catalog = discovered.ToArray(); return; }
                foreach (var info in discovered) if (!robots.ContainsKey(info.Id)) AddRobot(info.Id);
                catalog = discovered.ToArray();
                start = robots.Values.Where(r => discovered.Any(d => d.Enabled && d.Id == r.RobotId) && !r.Telemetry.Snapshot.IsRunning).ToArray();
                stop = robots.Values.Where(r => !discovered.Any(d => d.Enabled && d.Id == r.RobotId)).ToArray();
            }
            foreach (var robot in stop) StopRobot(robot);
            foreach (var robot in start) StartRobot(robot);
        }

        // Nút kết nối khởi động cả đội, không chỉ robot đang chọn trên giao diện.
        public void Start(string serverIpv4, int serverPort, bool monitor)
        {
            lock (gate)
            {
                if (disposed) throw new ObjectDisposedException("UdpFleetClient");
                if (running) throw new InvalidOperationException("Hãy ngừng phiên đội robot trước khi nối lại.");
                trafficGeometry.Reset();
                host = serverIpv4; port = serverPort; monitoring = monitor; running = true;
            }
            try { foreach (var robot in Connections.Where(r => Catalog.Length == 0 ? r.RobotId == "robot_1" : Catalog.Any(c => c.Enabled && c.Id == r.RobotId))) StartRobot(robot); }
            catch { Stop(); throw; }
        }

        // Cùng cổng server vẫn phân biệt robot nhờ robot_id; hệ điều hành chọn cổng nhận riêng cho client.
        private void StartRobot(RobotConnection robot)
        {
            lock (gate)
            {
                if (!running || disposed || robot.Telemetry.Snapshot.IsRunning) return;
                robot.Telemetry.Start(host, port, monitoring, robot.RobotId);
                if (monitoring && robot.Control != null) robot.Control.Start(host, port, robot.RobotId);
            }
        }

        private static void StopRobot(RobotConnection robot)
        { robot.Telemetry.Stop(); if (robot.Control != null) robot.Control.Stop(); }

        // Ngừng phiên toàn đội chỉ đóng socket SCADA; hủy chuyến ROS phải gửi lệnh cancel riêng.
        public void Stop()
        {
            lock (gate) { running = false; catalog = new RobotInfo[0]; trafficGeometry.Reset(); }
            foreach (var robot in Connections) StopRobot(robot);
            RaiseUpdated();
        }

        private void RaiseUpdated() { var handler = Updated; if (handler != null) handler(this, EventArgs.Empty); }

        public void Dispose()
        {
            lock (gate) { if (disposed) return; disposed = true; running = false; }
            foreach (var robot in Connections) robot.Dispose();
        }
    }
    #endregion

    #region TrafficGeometryCache · dữ liệu hoặc chức năng chuyên biệt
    internal sealed class TrafficGeometryCache
    {
        private readonly object gate = new object();
        private readonly Dictionary<string, Task<TrafficZone[]>> loads = new Dictionary<string, Task<TrafficZone[]>>();
        internal void Reset() { lock (gate) loads.Clear(); }
        internal Task<TrafficZone[]> GetAsync(string id, Func<Task<TrafficZone[]>> load)
        {
            TaskCompletionSource<TrafficZone[]> completion;
            lock (gate)
            {
                Task<TrafficZone[]> existing;
                if (loads.TryGetValue(id, out existing)) return existing;
                // Chỉ một tác vụ tải mỗi geometry_id; các robot chờ cùng kết quả của tối đa 128 trang.
                if (loads.Count >= 4) loads.Clear();
                completion = new TaskCompletionSource<TrafficZone[]>(TaskCreationOptions.RunContinuationsAsynchronously);
                loads[id] = completion.Task;
            }
            // Không gọi loader khi giữ khóa cache: loader cần khóa client, còn đổi epoch đi theo chiều ngược lại.
            // TaskCompletionSource được đăng ký trước để các robot khác vẫn chia sẻ đúng một lần tải.
            _ = CompleteLoad(id, load, completion);
            return completion.Task;
        }
        private async Task CompleteLoad(string id, Func<Task<TrafficZone[]>> load, TaskCompletionSource<TrafficZone[]> completion)
        {
            try { completion.TrySetResult(await load().ConfigureAwait(false)); }
            catch (Exception error)
            {
                lock (gate)
                {
                    Task<TrafficZone[]> current;
                    if (loads.TryGetValue(id, out current) && ReferenceEquals(current, completion.Task)) loads.Remove(id);
                }
                if (error is OperationCanceledException) completion.TrySetCanceled();
                else completion.TrySetException(error);
            }
        }
    }
    #endregion

}
