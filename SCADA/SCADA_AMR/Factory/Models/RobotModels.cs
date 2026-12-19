// 07 · Dữ liệu robot
// Các lớp chứa telemetry, pin, trạng thái tiếp quản, đích đặt tên và bản ghi chuyến. Chúng không mở socket hay điều khiển robot.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Runtime.Serialization;
using System.Xml.Linq;
using System.Diagnostics;
using System.Collections.Generic;

namespace SCADA_AMR.Models
{
    #region PoseTelemetry · dữ liệu hoặc chức năng chuyên biệt
    // Pose trong frame map: x/y tính bằng mét, yaw bằng radian; tuổi do nguồn ROS báo tách khỏi tuổi gói tại client.
    // double? cho phép thiếu số liệu: null nghĩa là chưa có, khác với tọa độ hợp lệ bằng 0.
    public sealed class PoseTelemetry
    {
        public string State { get; internal set; }
        public double? X { get; internal set; }
        public double? Y { get; internal set; }
        public double? Yaw { get; internal set; }
        public long? AgeMilliseconds { get; internal set; }
    }
    #endregion

    #region VelocityTelemetry · dữ liệu hoặc chức năng chuyên biệt
    // Vận tốc đo được gồm tuyến tính (m/s) và góc (rad/s); nullable biểu diễn trường chưa có nguồn dữ liệu.
    public sealed class VelocityTelemetry
    {
        public string State { get; internal set; }
        public double? Linear { get; internal set; }
        public double? Angular { get; internal set; }
        public long? AgeMilliseconds { get; internal set; }
    }
    #endregion

    #region NavigationTelemetry · dữ liệu hoặc chức năng chuyên biệt
    // Tóm tắt trạng thái Nav2 và goal đang theo dõi; ready=null nghĩa là bridge chưa xác định được độ sẵn sàng.
    public sealed class NavigationTelemetry
    {
        public bool? Ready { get; internal set; }
        public string State { get; internal set; }
        public string GoalId { get; internal set; }
    }
    #endregion

    #region TelemetryPacket · dữ liệu hoặc chức năng chuyên biệt
    // Ảnh telemetry v1 gộp pose, vận tốc, Nav2 và clock; BridgeId + Sequence xác định phiên và thứ tự nguồn.
    // Deserialize đổi byte UDP thành các đối tượng dữ liệu; lớp này không truy cập trực tiếp ROS.
    public sealed class TelemetryPacket
    {
        public int Version { get; internal set; }
        public string Type { get; internal set; }
        public string RequestId { get; internal set; }
        public string RobotId { get; internal set; }
        public string BridgeId { get; internal set; }
        public long Sequence { get; internal set; }
        public string FrameId { get; internal set; }
        public double? SimTimeSeconds { get; internal set; }
        public string ClockState { get; internal set; }
        public PoseTelemetry Pose { get; internal set; }
        public VelocityTelemetry Velocity { get; internal set; }
        public NavigationTelemetry Navigation { get; internal set; }
        public BatteryTelemetry Battery { get; internal set; }

        public static TelemetryPacket Deserialize(byte[] data) { return FromJson(StrictJson.Parse(data)); }
        // Kiểm tra phần bao v1 trước, rồi xác thực metadata và từng nhóm nguồn để không hiển thị gói nửa hợp lệ.
        internal static TelemetryPacket FromJson(XElement root)
        {
            var envelope = UdpPacket.FromJson(root);
            if (envelope.Type != "telemetry") throw new SerializationException("Cần bản tin telemetry.");
            var packet = new TelemetryPacket
            {
                Version = envelope.Version, Type = envelope.Type, RequestId = envelope.RequestId, RobotId = envelope.RobotId,
                BridgeId = StrictJson.String(root, "bridge_id"), Sequence = StrictJson.Integer(root, "seq", false).Value,
                FrameId = StrictJson.String(root, "frame_id"), SimTimeSeconds = StrictJson.Number(root, "sim_time"),
                ClockState = StrictJson.String(root, "clock_state")
            };
            // Chỉ frame map được chấp nhận; clock_state cho biết /clock tiến, đứng hoặc chưa có.
            // sim_time là giây mô phỏng và có thể null, không thay đồng hồ timeout của WinForms.
            StrictJson.HexId(packet.BridgeId, "bridge_id", false);
            if (packet.Sequence < 1 || packet.FrameId != "map" || packet.SimTimeSeconds < 0)
                throw new SerializationException("seq, frame_id hoặc sim_time không hợp lệ.");
            StrictJson.Enum(packet.ClockState, "running", "not_advancing", "missing");
            var pose = StrictJson.Field(root, "pose", "object");
            packet.Pose = new PoseTelemetry { State = StrictJson.String(pose, "state"), X = StrictJson.Number(pose, "x"),
                Y = StrictJson.Number(pose, "y"), Yaw = StrictJson.Number(pose, "yaw"), AgeMilliseconds = StrictJson.Integer(pose, "age_ms", true) };
            ValidateSource(packet.Pose.State, packet.Pose.AgeMilliseconds, packet.Pose.X, packet.Pose.Y, packet.Pose.Yaw);
            var velocity = StrictJson.Field(root, "velocity", "object");
            packet.Velocity = new VelocityTelemetry { State = StrictJson.String(velocity, "state"), Linear = StrictJson.Number(velocity, "linear"),
                Angular = StrictJson.Number(velocity, "angular"), AgeMilliseconds = StrictJson.Integer(velocity, "age_ms", true) };
            ValidateSource(packet.Velocity.State, packet.Velocity.AgeMilliseconds, packet.Velocity.Linear, packet.Velocity.Angular);
            // Trạng thái action và UUID goal được kiểm tra độc lập; goal_id có thể null khi chưa có goal.
            var navigation = StrictJson.Field(root, "nav", "object");
            packet.Navigation = new NavigationTelemetry { Ready = StrictJson.Boolean(navigation, "ready"),
                State = StrictJson.String(navigation, "state"), GoalId = StrictJson.String(navigation, "goal_id", true) };
            StrictJson.Enum(packet.Navigation.State, "unknown", "idle", "accepted", "executing", "canceling", "succeeded", "canceled", "aborted");
            StrictJson.HexId(packet.Navigation.GoalId, "goal_id", true);
            packet.Battery = BatteryTelemetry.FromJson(root);
            return packet;
        }
        // missing buộc age và mọi giá trị là null; fresh/stale buộc có tuổi và số liệu đầy đủ.
        // stale vẫn giữ giá trị cuối để hiển thị nhưng không được diễn giải như một mẫu mới.
        private static void ValidateSource(string state, long? age, params double?[] values)
        {
            StrictJson.Enum(state, "fresh", "stale", "missing");
            if (age < 0 || age > Int32.MaxValue) throw new SerializationException("Tuổi dữ liệu ngoài khoảng hợp lệ.");
            bool missing = state == "missing";
            if (age.HasValue == missing) throw new SerializationException("Tuổi dữ liệu không khớp trạng thái nguồn.");
            foreach (var value in values)
                if (value.HasValue == missing) throw new SerializationException("Giá trị không khớp trạng thái nguồn.");
        }
    }
    #endregion

    #region BatteryTelemetry · dữ liệu hoặc chức năng chuyên biệt
    // Mức pin do ROS quyết định; WinForms chỉ kiểm tra và hiển thị ảnh chụp nhận được.
    public sealed class BatteryTelemetry
    {
        public string State { get; internal set; }
        public double? Percent { get; internal set; }
        public string Phase { get; internal set; }
        public string Charger { get; internal set; }
        public double? ChargeSeconds { get; internal set; }
        public double? ReadySeconds { get; internal set; }
        public double? RangeMeters { get; internal set; }
        public string Reason { get; internal set; }

        internal static BatteryTelemetry FromJson(XElement root)
        {
            // Bridge cũ hoặc layout chưa bật pin vẫn gửi telemetry hợp lệ.
            if (root.Element("battery") == null) return null;
            var value = StrictJson.Field(root, "battery", "object");
            var result = new BatteryTelemetry {
                State = StrictJson.String(value, "state"), Percent = StrictJson.Number(value, "percent"),
                Phase = StrictJson.String(value, "phase"), Charger = StrictJson.String(value, "charger"),
                ChargeSeconds = StrictJson.Number(value, "charge_seconds"),
                ReadySeconds = StrictJson.Number(value, "ready_seconds"),
                RangeMeters = StrictJson.Number(value, "range_m"), Reason = StrictJson.String(value, "reason")
            };
            StrictJson.Enum(result.State, "fresh", "stale", "missing");
            StrictJson.Enum(result.Phase, "working", "low", "stopping", "finishing_delivery", "returning",
                "starting_charge", "charging", "releasing", "ready", "fault");
            if (result.Percent < 0 || result.Percent > 100 || result.ChargeSeconds < 0 ||
                result.ReadySeconds < 0 || result.RangeMeters < 0 ||
                (result.State == "missing") == result.Percent.HasValue || result.Charger.Length > 32)
                throw new SerializationException("Dữ liệu pin không hợp lệ.");
            return result;
        }
    }
    #endregion

    #region OperatorControlState · dữ liệu hoặc chức năng chuyên biệt
    public sealed class OperatorControlState
    {
        public string RobotId, BridgeId, ControlEpoch, ControlMode, Owner, StopId, Reason;
        public bool IsFresh, CanJog, JogActive, CanRelease, CanReset, EmergencyStop, AllStopped;
        public int StoppedCount, TotalRobots;
        public long Revision;
        public long ReceivedAtTicks;
        public OperatorControlState Copy() { return (OperatorControlState)MemberwiseClone(); }
    }
    #endregion

    #region NamedDestination · dữ liệu hoặc chức năng chuyên biệt
    // Model chỉ chứa dữ liệu, không gửi mạng. DataContract/DataMember cho phép lưu dữ liệu thành XML.
    // Một điểm có tên gắn với robot và bản đồ cụ thể; X/Y dùng mét, Yaw dùng radian.
    [DataContract]
    public sealed class NamedDestination
    {
        [DataMember] public string Id { get; set; }
        [DataMember] public string RobotId { get; set; }
        [DataMember] public string MapIdentity { get; set; }
        [DataMember] public string Name { get; set; }
        [DataMember] public double X { get; set; }
        [DataMember] public double Y { get; set; }
        [DataMember] public double Yaw { get; set; }
        public override string ToString() { return Name; }
    }
    #endregion

    #region TripRecord · dữ liệu hoặc chức năng chuyên biệt

    // TaskId là mã chuyến dễ tra ở SCADA; CommandId là mã lệnh UDP; GoalId là mã action Nav2.
    // BridgeId phân biệt các lần gateway khởi động; bộ ID này tránh gộp nhầm lịch sử.
    // Các mốc Utc dùng giờ chuẩn; UI đổi sang giờ địa phương khi hiển thị.
    [DataContract]
    public sealed class TripRecord
    {
        [DataMember(EmitDefaultValue = false)] public string LayoutId { get; set; }
        [DataMember(EmitDefaultValue = false)] public string TaskId { get; set; }
        [DataMember] public string CommandId { get; set; }
        [DataMember] public string RobotId { get; set; }
        [DataMember] public string MapIdentity { get; set; }
        [DataMember] public string BridgeId { get; set; }
        [DataMember] public string GoalId { get; set; }
        [DataMember] public string Label { get; set; }
        [DataMember] public double? X { get; set; }
        [DataMember] public double? Y { get; set; }
        [DataMember] public double? Yaw { get; set; }
        [DataMember] public DateTime StartedUtc { get; set; }
        [DataMember] public DateTime UpdatedUtc { get; set; }
        // DateTime? cho phép null: chuyến chưa có kết quả cuối không được tự điền thời điểm kết thúc.
        [DataMember] public DateTime? EndedUtc { get; set; }
        [DataMember] public string State { get; set; }
        [DataMember] public string Reason { get; set; }
    }
    #endregion

    #region OperatorData · dữ liệu hoặc chức năng chuyên biệt

    // Gốc của file dữ liệu cục bộ: phiên bản định dạng, các điểm đã lưu và lịch sử chuyến toàn đội.
    [DataContract]
    public sealed class OperatorData
    {
        [DataMember] public int Version { get; set; }
        [DataMember] public List<NamedDestination> Destinations { get; set; }
        [DataMember] public List<TripRecord> Trips { get; set; }
        public OperatorData() { Version = 1; Destinations = new List<NamedDestination>(); Trips = new List<TripRecord>(); }
    }
    #endregion

}
