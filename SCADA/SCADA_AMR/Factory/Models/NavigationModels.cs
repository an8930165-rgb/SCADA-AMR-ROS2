// 09 · Dữ liệu điều hướng
// Pose, đường đi, vùng quyền, trạng thái lệnh và các trang dữ liệu UDP. ID kỹ thuật giữ nguyên để đối chiếu phản hồi.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.Serialization;
using System.Runtime.Serialization.Json;
using System.Text;
using System.Xml.Linq;

namespace SCADA_AMR.Models
{
    #region RobotInfo · dữ liệu hoặc chức năng chuyên biệt
    // Mô tả robot do bridge công bố để giao diện chọn đúng robot, namespace và base frame ROS.
    // Id được ghi vào robot_id của gói UDP; Namespace cho biết nhóm node/topic riêng bên ROS.
    public sealed class RobotInfo
    {
        public string Id { get; set; }
        public string Name { get; set; }
        public string Namespace { get; set; }
        public string BaseFrame { get; set; }
        public bool Enabled { get; set; }
        public override string ToString() { return Name + " (" + Id + ")"; }
    }
    #endregion

    #region MapPose · dữ liệu hoặc chức năng chuyên biệt
    // Pose mặt phẳng trong frame map: x/y là mét, yaw là radian; label chỉ là tên hiển thị tùy chọn.
    [DataContract]
    public sealed class MapPose
    {
        [DataMember(Name = "x", Order = 0)] public double X { get; set; }
        [DataMember(Name = "y", Order = 1)] public double Y { get; set; }
        [DataMember(Name = "yaw", Order = 2)] public double Yaw { get; set; }
        [DataMember(Name = "label", Order = 3, EmitDefaultValue = false)] public string Label { get; set; }
    }
    #endregion

    #region GoalValidation · dữ liệu hoặc chức năng chuyên biệt
    // Kết quả kiểm tra đích chỉ đọc: không cấp quyền chạy và không tạo lệnh điều hướng.
    // Khoảng hở đo theo map phía ROS; toàn tuyến vẫn cần Nav2 kiểm tra khi thực sự gửi lệnh.
    public sealed class GoalValidation
    {
        public long SessionId { get; set; }
        public string RobotId { get; set; }
        public string BridgeId { get; set; }
        public bool Valid { get; set; }
        public string Reason { get; set; }
        public double? ClearanceMeters { get; set; }
        public double? RequiredClearanceMeters { get; set; }
        public MapPose SuggestedPose { get; set; }
    }
    #endregion

    #region PathPoint · dữ liệu hoặc chức năng chuyên biệt
    // Một điểm x/y trong đường toàn cục; không chứa hướng vì đường UDP chỉ phục vụ vẽ hình học.
    public sealed class PathPoint
    {
        public double X { get; set; }
        public double Y { get; set; }
    }
    #endregion

    #region TrafficZone · dữ liệu hoặc chức năng chuyên biệt
    // Traffic is independent of Nav2 command state and command admission freshness.
    // Một vùng chữ nhật cố định trong hệ map, đơn vị mét; Owner có thể null nếu chưa có robot giữ.
    // State của vùng (free/reserved/occupied/unknown) khác trạng thái chuyến đi của robot.
    public sealed class TrafficZone
    {
        public string Id { get; set; }
        public double XMin { get; set; }
        public double YMin { get; set; }
        public double XMax { get; set; }
        public double YMax { get; set; }
        public string Owner { get; set; }
        public string State { get; set; }
    }
    #endregion

    #region TrafficSnapshot · dữ liệu hoặc chức năng chuyên biệt
    // Ảnh chụp điều phối cho một robot kèm danh sách vùng toàn kho; tuổi tính bằng mili giây.
    // Owned là ID vùng robot giữ, WaitingFor/BlockingRobot mô tả vì sao đang chờ.
    // Độ mới giao thông chỉ phục vụ hiển thị, không tự gia hạn quyền gửi lệnh.
    public sealed class TrafficSnapshot
    {
        public bool Available { get; set; }
        public bool Enabled { get; set; }
        public bool IsFresh { get; set; }
        public string State { get; set; }
        public string Reason { get; set; }
        public string WaitingFor { get; set; }
        public string BlockingRobot { get; set; }
        public string GeometryId { get; set; }
        public string Revision { get; set; }
        public double WaitMilliseconds { get; set; }
        // WAIT thật và nguyên nhân dừng do ROS đo; null nghĩa là backend chưa hỗ trợ.
        public string WaitMode {get;set;}
        public string WaitId {get;set;}
        public string HoldCause {get;set;}
        public double HoldMilliseconds {get;set;}
        public double? AgeMilliseconds { get; set; }
        public string[] Owned { get; set; }
        public TrafficZone[] Zones { get; set; }
        // Đường tâm + bán kính lấy nguyên từ spatial_paths, không suy từ path Nav2.
        public bool HasCorridor { get; set; }
        public bool SourceFresh { get; set; } = true;
        public double CorridorRadius { get; set; }
        public PathPoint[] Corridor { get; set; } = new PathPoint[0];
    }
    #endregion

    #region ControlFeedback · dữ liệu hoặc chức năng chuyên biệt
    // Phản hồi tiến trình Nav2: khoảng cách còn lại, thời gian đã chạy, ETA và số lần recovery.
    // Giá trị nullable giữ được ý nghĩa chưa biết của nguồn thay vì tự gán 0.
    public sealed class ControlFeedback
    {
        public double? Distance { get; set; }
        public double? Elapsed { get; set; }
        public double? Eta { get; set; }
        public int? Recoveries { get; set; }
    }
    #endregion

    #region ControlCommand · dữ liệu hoặc chức năng chuyên biệt
    // Bản ghi một lệnh nghiệp vụ; command_id khác goal_id vì cancel/initial_pose cũng là lệnh nhưng không tạo goal mới.
    public sealed class ControlCommand
    {
        public string CommandId { get; set; }
        public string Kind { get; set; }
        public string State { get; set; }
        public string Reason { get; set; }
        public string GoalId { get; set; }
        public string RobotId { get; set; }
        public string BridgeId { get; set; }
        public MapPose Target { get; set; }
        public DateTime CreatedUtc { get; set; }
        public DateTime UpdatedUtc { get; set; }
        public double? CreatedSimulationSeconds { get; set; }
        // unknown còn cần đối chiếu; chỉ thành công, hủy, abort hoặc bị từ chối mới là kết quả cuối.
        public bool IsTerminal
        {
            get { return State == "succeeded" || State == "canceled" || State == "aborted" || State == "rejected"; }
        }
    }
    #endregion

    #region ControlSnapshot · dữ liệu hoặc chức năng chuyên biệt
    // Dữ liệu đọc cho giao diện: quyền thao tác đã tổng hợp, trạng thái robot, đường đi và thống kê kênh v2.
    // IsFresh nói về tuổi state ở client; PathAgeMilliseconds nói về tuổi đường từ nguồn cộng thời gian đã trôi.
    public sealed class ControlSnapshot
    {
        public LayoutInfo Layout { get; set; }
        public bool LayoutMatches { get; set; }
        public long SessionId { get; set; }
        public bool IsRunning { get; set; }
        public bool IsFresh { get; set; }
        public bool CanNavigate { get; set; }
        public bool CanCancel { get; set; }
        public bool CanInitialize { get; set; }
        public string RobotId { get; set; }
        public string BridgeId { get; set; }
        public string State { get; set; }
        public string Owner { get; set; }
        public string Reason { get; set; }
        public string ActiveCommandId { get; set; }
        public string LastCommandId { get; set; }
        public string GoalId { get; set; }
        public MapPose Target { get; set; }
        public ControlFeedback Feedback { get; set; }
        public RobotInfo[] Robots { get; set; }
        public PathPoint[] Path { get; set; }
        public string PathId { get; set; }
        public string PathState { get; set; }
        public double? PathAgeMilliseconds { get; set; }
        // Tuổi hình học khác với tuổi ROS xác nhận vẫn dùng đúng tuyến/goal.
        public string PathConfirmationState { get; set; }
        public double? PathConfirmationAgeMilliseconds { get; set; }
        public string PathDisplayState
        { get { return !IsFresh ? "unconfirmed" : PathConfirmationState ?? (PathState == "fresh" ? "current" : "unconfirmed"); } }
        public long SentCount { get; set; }
        public long ReceivedCount { get; set; }
        public long TimeoutCount { get; set; }
        public long RetryCount { get; set; }
        public int PendingCount { get; set; }
        public double? LastRttMilliseconds { get; set; }
        public DateTime? ReceivedUtc { get; set; }
        public TrafficSnapshot Traffic { get; set; }
    }
    #endregion

    #region ControlCommandEventArgs · dữ liệu hoặc chức năng chuyên biệt
    // Gắn SessionId vào thông báo lệnh để bên nhận lọc cập nhật của phiên kết nối cũ.
    public sealed class ControlCommandEventArgs : EventArgs
    {
        public ControlCommand Command { get; set; }
        public long SessionId { get; set; }
    }
    #endregion

    #region ControlLogEventArgs · dữ liệu hoặc chức năng chuyên biệt
    // Thông tin nhật ký có hướng TX/RX/INFO, nội dung và phiên tạo thông báo.
    public sealed class ControlLogEventArgs : EventArgs
    {
        public string ManualDriveId { get; set; }
        public string Direction { get; set; }
        public string Message { get; set; }
        public long SessionId { get; set; }
    }
    #endregion

    #region ControlRequest · dữ liệu hoặc chức năng chuyên biệt

    // Mô hình v2 bổ sung client/bridge/lease/command sequence mà không thay cấu trúc telemetry v1.
    // V2 is deliberately separate from the unchanged version-1 telemetry parser.
    [DataContract]
    internal sealed class ControlRequest
    {
        [DataMember(Name = "version", Order = 0)] public int Version = 2;
        [DataMember(Name = "type", Order = 1)] public string Type;
        [DataMember(Name = "request_id", Order = 2)] public string RequestId;
        [DataMember(Name = "robot_id", Order = 3)] public string RobotId;
        [DataMember(Name = "client_id", Order = 4)] public string ClientId;
        // Các trường riêng cho từng loại yêu cầu được bỏ khỏi JSON khi null để mỗi gói chỉ mang dữ liệu cần thiết.
        // Mutation cần bridge_id/lease_id/command_id/command_seq; get_path dùng path_id/offset để lấy trang.
        [DataMember(Name = "bridge_id", EmitDefaultValue = false)] public string BridgeId;
        [DataMember(Name = "lease_id", EmitDefaultValue = false)] public string LeaseId;
        [DataMember(Name = "command_id", EmitDefaultValue = false)] public string CommandId;
        [DataMember(Name = "command_seq", EmitDefaultValue = false)] public long? CommandSequence;
        [DataMember(Name = "target_command_id", EmitDefaultValue = false)] public string TargetCommandId;
        [DataMember(Name = "pose", EmitDefaultValue = false)] public MapPose Pose;
        [DataMember(Name = "label", EmitDefaultValue = false)] public string Label;
        [DataMember(Name = "path_id", EmitDefaultValue = false)] public string PathId;
        [DataMember(Name = "offset", EmitDefaultValue = false)] public int? Offset;
        [DataMember(Name = "snapshot_id", EmitDefaultValue = false)] public string CorridorSnapshotId;
        [DataMember(Name = "layout_id", EmitDefaultValue = false)] public string LayoutId;
        [DataMember(Name = "layout_revision", EmitDefaultValue = false)] public string LayoutRevision;
        [DataMember(Name = "session_id", EmitDefaultValue = false)] public string SimulationSession;
        [DataMember(Name = "action", EmitDefaultValue = false)] public string Action;
        [DataMember(Name = "role", EmitDefaultValue = false)] public string WarehouseRole;
        [DataMember(Name = "assignment_revision", EmitDefaultValue = false)] public long? AssignmentRevision;
        [DataMember(Name = "cursor", EmitDefaultValue = false)] public long? EventCursor;
        [DataMember(Name = "snapshot_revision", EmitDefaultValue = false)] public long? SnapshotRevision;
        [DataMember(Name = "stop_id", EmitDefaultValue = false)] public string StopId;
        [DataMember(Name = "drive_id", EmitDefaultValue = false)] public string DriveId;
        [DataMember(Name = "drive_seq", EmitDefaultValue = false)] public long? DriveSequence;
        [DataMember(Name = "linear", EmitDefaultValue = false)] public double? ManualLinear;
        [DataMember(Name = "angular", EmitDefaultValue = false)] public double? ManualAngular;
        [DataMember(Name = "scope", EmitDefaultValue = false)] public string AnalyticsScope;
        [DataMember(Name = "from_ms", EmitDefaultValue = false)] public long? AnalyticsFrom;
        [DataMember(Name = "to_ms", EmitDefaultValue = false)] public long? AnalyticsTo;
        [DataMember(Name="filter_robot",EmitDefaultValue=false)] public string WaitRobot;
        [DataMember(Name="status",EmitDefaultValue=false)] public string WaitStatus;
        // Serializer giữ tên khóa theo giao thức Python; giới hạn áp dụng cho byte UTF-8 đã mã hóa.
        internal byte[] Serialize()
        {
            using (var stream = new MemoryStream())
            {
                new DataContractJsonSerializer(typeof(ControlRequest)).WriteObject(stream, this);
                var bytes = stream.ToArray();
                if (bytes.Length > UdpPacket.MaximumDatagramBytes) throw new SerializationException("Lệnh vượt 1024 byte.");
                return bytes;
            }
        }
    }
    #endregion

    #region ControlReply · dữ liệu hoặc chức năng chuyên biệt
    // Kết quả parse nội bộ, chỉ một nhóm State/Command/Robots/Page được điền tùy loại phản hồi.
    internal sealed class ControlReply
    {
        internal string Type, RequestId, RobotId, BridgeId, Reason, LeaseId;
        internal int LeaseMilliseconds;
        internal long SequenceFloor;
        internal GoalValidation Validation;
        internal LayoutInfo Layout;
        internal FactorySnapshot Factory;
        internal AnalyticsPage Analytics;
        internal WaitHistoryPage WaitHistory;
        internal OperatorControlState Operator;
        internal FactoryRobot FactoryRobot;
        internal WarehouseEvents FactoryEvents;
        internal WarehouseSnapshot Warehouse;
        internal WarehouseRobot WarehouseRobot;
        internal WarehouseEvents WarehouseEvents;
        internal ControlSnapshot State;
        internal ControlCommand Command;
        internal RobotInfo[] Robots;
        internal PathPage Page;
        internal TrafficPage Traffic;
        internal TrafficGeometryPage Geometry;
        internal TrafficStatePage TrafficState;
        internal TrafficCorridorPage Corridor;
    }
    #endregion

    #region TrafficPage · dữ liệu hoặc chức năng chuyên biệt
    // Gateway chia danh sách vùng thành các trang nhỏ để mỗi gói UDP không vượt 1024 byte.
    // Offset là vị trí bắt đầu trang, Total là tổng số vùng cần ghép ở UdpControlClient.
    internal sealed class TrafficPage
    {
        internal TrafficSnapshot Snapshot;
        internal int Offset, Total;
    }
    #endregion

    #region TrafficGeometryPage · dữ liệu hoặc chức năng chuyên biệt
    // Hình học bất biến được tải một lần; trạng thái động gửi riêng theo chỉ số vùng.
    internal sealed class TrafficGeometryPage
    {
        internal string GeometryId;
        internal int Offset, Total;
        internal TrafficZone[] Zones;
    }
    #endregion

    #region TrafficCorridorPage · dữ liệu hoặc chức năng chuyên biệt
    internal sealed class TrafficCorridorPage
    {
        internal string SnapshotId;
        internal int Offset, Total;
        internal TrafficSnapshot Snapshot;
        internal PathPoint[] Points;
    }
    #endregion

    #region TrafficStateRow · dữ liệu hoặc chức năng chuyên biệt
    internal sealed class TrafficStateRow
    {
        internal int Index;
        internal string Owner, State;
    }
    #endregion

    #region TrafficStatePage · dữ liệu hoặc chức năng chuyên biệt
    internal sealed class TrafficStatePage
    {
        internal string GeometryId, Revision;
        internal int Offset, Total;
        internal TrafficSnapshot Snapshot;
        internal TrafficStateRow[] Rows;
    }
    #endregion

    #region PathPage · dữ liệu hoặc chức năng chuyên biệt
    // Trang đường gồm tối đa 12 điểm, offset và total; path_id phân biệt các đường planner tạo cho cùng goal.
    internal sealed class PathPage
    {
        internal string PathId, GoalId, FrameId, State, ConfirmationState;
        internal double? AgeMilliseconds, ConfirmationAgeMilliseconds;
        internal int Offset, Total;
        internal PathPoint[] Points;
    }
    #endregion

}
