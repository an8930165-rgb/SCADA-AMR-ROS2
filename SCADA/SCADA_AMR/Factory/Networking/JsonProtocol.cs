// 11 · Hợp đồng UDP JSON
// Kiểm tra định dạng/giới hạn gói tin, chuyển JSON thành các Models và lắp các trang đường đi. Namespace Models giữ nguyên để không đổi API hiện có.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.Serialization;
using System.Runtime.Serialization.Json;
using System.Text;
using System.Xml;
using System.Xml.Linq;
using System.Collections.Generic;
using System.Diagnostics;
using System.Text.RegularExpressions;

namespace SCADA_AMR.Models
{
    #region UdpPacket · dữ liệu hoặc chức năng chuyên biệt
    // Phần bao chung của giao thức UDP v1; DataMember giữ đúng tên khóa JSON mà Python bridge sử dụng.
    [DataContract]
    public sealed class UdpPacket
    {
        public const int MaximumDatagramBytes = 1024;
        // Tên thuộc tính C# có thể khác khóa trên dây; Name giữ khóa JSON khớp code Python.
        [DataMember(Name = "version", IsRequired = true, Order = 0)] public int Version { get; set; }
        [DataMember(Name = "type", IsRequired = true, Order = 1)] public string Type { get; set; }
        [DataMember(Name = "request_id", IsRequired = true, Order = 2)] public string RequestId { get; set; }
        [DataMember(Name = "robot_id", IsRequired = true, Order = 3)] public string RobotId { get; set; }

        // Mỗi lần hỏi sinh request_id UUID mới; phản hồi cần trả cùng ID để client ghép đúng yêu cầu.
        public static UdpPacket CreateTelemetryRequest(string robotId = "robot_1") { return CreateRequest("get_telemetry", robotId); }
        private static UdpPacket CreateRequest(string type, string robotId)
        {
            return new UdpPacket { Version = 1, Type = type, RequestId = Guid.NewGuid().ToString("N"), RobotId = robotId };
        }
        // Kiểm tra nội dung trước khi serialize, rồi đo số byte thật thay vì số ký tự để giữ datagram <= 1024 byte.
        public byte[] Serialize()
        {
            Validate();
            using (var stream = new MemoryStream())
            {
                new DataContractJsonSerializer(typeof(UdpPacket)).WriteObject(stream, this);
                var data = stream.ToArray();
                if (data.Length > MaximumDatagramBytes) throw new SerializationException("Bản tin vượt quá 1024 byte.");
                return data;
            }
        }
        // Serialize: đối tượng C# -> JSON UTF-8 dạng byte; Deserialize thực hiện chiều ngược lại.
        public static UdpPacket Deserialize(byte[] data) { return FromJson(StrictJson.Parse(data)); }
        // Đọc phần bao từ cây JSON đã kiểm tra kiểu; chỉ version là số nguyên 1 mới vào bộ xử lý v1.
        internal static UdpPacket FromJson(XElement root)
        {
            if (StrictJson.Integer(root, "version", false) != 1) throw new SerializationException("Chỉ hỗ trợ version số nguyên 1.");
            var packet = new UdpPacket
            {
                Version = 1, Type = StrictJson.String(root, "type"),
                RequestId = StrictJson.String(root, "request_id"), RobotId = StrictJson.String(root, "robot_id")
            };
            packet.Validate();
            return packet;
        }
        // Giới hạn loại gói và hình thức ID để không ghép phản hồi sai hoặc đưa tên robot ngoài giao thức vào hệ thống.
        private void Validate()
        {
            if (Version != 1 || (Type != "get_telemetry" && Type != "telemetry") || String.IsNullOrEmpty(RobotId) || RobotId.Length > 64 || RobotId.Any(c => !Char.IsLetterOrDigit(c) && c != '_' && c != '-'))
                throw new SerializationException("Version, loại bản tin hoặc robot_id không được hỗ trợ.");
            if (String.IsNullOrEmpty(RequestId) || RequestId.Length > 64 || RequestId.Any(c =>
                !(c >= 'A' && c <= 'Z') && !(c >= 'a' && c <= 'z') && !(c >= '0' && c <= '9') && c != '_' && c != '-'))
                throw new SerializationException("request_id cần 1–64 ký tự ASCII: chữ, số, _ hoặc -.");
        }
    }
    #endregion

    #region StrictJson · dữ liệu hoặc chức năng chuyên biệt

    // Serializer của .NET có thể ép kiểu JSON; lớp này đọc kiểu token gốc để từ chối chuỗi giả số/boolean.
    // Trường chưa biết vẫn được giữ tương thích về sau, nhưng trường đang dùng phải đúng kiểu và hợp lệ.
    // The framework serializer accepts some JSON type coercions. Validate the original
    // JSON token types before consuming any value; unknown fields remain forward compatible.
    internal static class StrictJson
    {
        // Hàng rào đầu tiên ở mức byte: gói 1..1024 byte, UTF-8 hợp lệ, độ sâu <= 8 và gốc là JSON object.
        internal static XElement Parse(byte[] data)
        {
            if (data == null || data.Length == 0 || data.Length > UdpPacket.MaximumDatagramBytes)
                throw new SerializationException("Bản tin phải có từ 1 đến 1024 byte.");
            // throwOnInvalidBytes=true từ chối UTF-8 lỗi thay vì âm thầm thay bằng ký tự thay thế.
            new UTF8Encoding(false, true).GetString(data);
            using (var reader = JsonReaderWriterFactory.CreateJsonReader(data,
                new XmlDictionaryReaderQuotas { MaxDepth = 8, MaxStringContentLength = 1024 }))
            {
                var root = XDocument.Load(reader).Root;
                if (root == null || (string)root.Attribute("type") != "object") throw new SerializationException("Bản tin phải là JSON object.");
                // Kiểm tra khóa trùng trong mọi object; không cho parser chọn ngầm một trong hai giá trị mâu thuẫn.
                if (root.DescendantsAndSelf().Where(e => (string)e.Attribute("type") == "object")
                    .Any(e => e.Elements().GroupBy(f => (string)f.Attribute("item") ?? f.Name.LocalName).Any(g => g.Count() != 1)))
                    throw new SerializationException("Không được trùng khóa JSON.");
                return root;
            }
        }
        // Trường bắt buộc phải tồn tại; nullable cho phép token null nhưng không cho phép thiếu khóa.
        // JSON được biểu diễn thành XElement có thuộc tính type, dùng để kiểm tra kiểu trước khi đọc Value.
        internal static XElement Field(XElement parent, string name, string type, bool nullable = false)
        {
            var field = parent.Element(name);
            if (field == null) throw new SerializationException("Thiếu trường " + name + ".");
            string actual = (string)field.Attribute("type");
            if (nullable && actual == "null" && !field.HasElements) return null;
            if (actual != type || (type != "object" && field.HasElements)) throw new SerializationException("Sai kiểu dữ liệu: " + name + ".");
            return field;
        }
        internal static string String(XElement parent, string name, bool nullable = false)
        {
            var field = Field(parent, name, "string", nullable); return field == null ? null : field.Value;
        }
        // Chỉ số nguyên thập phân có dấu; không chấp nhận 1.0 hoặc dạng mũ dù chúng là JSON number.
        internal static long? Integer(XElement parent, string name, bool nullable)
        {
            var field = Field(parent, name, "number", nullable); if (field == null) return null;
            long value;
            if (!Int64.TryParse(field.Value, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out value))
                throw new SerializationException("Cần số nguyên hợp lệ: " + name + ".");
            return value;
        }
        // Dùng dấu chấm theo InvariantCulture và bỏ NaN/vô cực để tọa độ, vận tốc và tuổi dữ liệu hữu hạn.
        internal static double? Number(XElement parent, string name, bool nullable = true)
        {
            var field = Field(parent, name, "number", nullable); if (field == null) return null;
            double value;
            if (!Double.TryParse(field.Value, NumberStyles.Float, CultureInfo.InvariantCulture, out value) || Double.IsNaN(value) || Double.IsInfinity(value))
                throw new SerializationException("Cần số hữu hạn: " + name + ".");
            return value;
        }
        // Phân biệt rõ true, false và null, tránh coi nguồn chưa biết là false.
        internal static bool? Boolean(XElement parent, string name)
        {
            var field = Field(parent, name, "boolean", true); if (field == null) return null;
            if (field.Value == "true") return true;
            if (field.Value == "false") return false;
            throw new SerializationException("Cần boolean: " + name + ".");
        }
        // Trạng thái dạng chuỗi phải thuộc tập giá trị giao thức để UI không diễn giải một trạng thái lạ.
        internal static void Enum(string value, params string[] choices)
        {
            if (!choices.Contains(value)) throw new SerializationException("Giá trị trạng thái không được hỗ trợ: " + value + ".");
        }
        // UUID trên dây dùng 32 ký tự hex liên tục, không có dấu gạch; null chỉ hợp lệ khi trường cho phép.
        internal static void HexId(string value, string name, bool nullable)
        {
            if (nullable && value == null) return;
            if (value == null || value.Length != 32 || value.Any(c => !Uri.IsHexDigit(c))) throw new SerializationException("UUID không hợp lệ: " + name + ".");
        }
    }
    #endregion

    #region ControlWire · dữ liệu hoặc chức năng chuyên biệt
    // Ranh giới JSON v2: kiểm tra kiểu token, độ dài byte, UUID, trạng thái và phạm vi số trước khi sử dụng.
    internal static class ControlWire
    {
        internal static ControlReply Parse(byte[] bytes)
        {
            var root = StrictJson.Parse(bytes);
            if (StrictJson.Integer(root, "version", false) != 2) throw new SerializationException("Cần giao thức version 2.");
            var reply = new ControlReply { Type = Text(root, "type", 32), RequestId = Id(root, "request_id"),
                RobotId = Text(root, "robot_id", 64), BridgeId = Id(root, "bridge_id") };
            // Phân nhánh theo type sau khi xác thực envelope, tránh đọc nhầm schema của một loại bản tin khác.
            switch (reply.Type)
            {
                case "analytics_page": reply.Analytics = AnalyticsWire.Parse(root); break;
                case "wait_history_page": reply.WaitHistory = WaitHistoryWire.Parse(root); break;
                case "operator_state": reply.Operator = OperatorControlWire.Parse(root); break;
                case "factory_state": reply.Factory = FactoryWire.State(root); break;
                case "factory_robot": reply.FactoryRobot = FactoryWire.Robot(root); break;
                case "factory_events": reply.FactoryEvents = WarehouseWire.Events(root,true); break;
                case "warehouse_state": reply.Warehouse = WarehouseWire.State(root); break;
                case "warehouse_robot": reply.WarehouseRobot = WarehouseWire.Robot(root); break;
                case "warehouse_events": reply.WarehouseEvents = WarehouseWire.Events(root); break;
                case "layout_state":
                    reply.Layout = new LayoutInfo { LayoutId = Text(root, "layout_id", 16),
                        Name = Text(root, "name", 64), MapIdentity = Text(root, "map_identity", 64),
                        WorldHash = Text(root, "world_hash", 64), Revision = Text(root, "layout_revision", 64),
                        Ready = Bool(root, "ready") };
                    reply.Layout.Validate();
                    break;
                case "error": reply.Reason = Text(root, "reason", 128); break;
                case "goal_validation":
                    reply.Validation = new GoalValidation { RobotId = reply.RobotId, BridgeId = reply.BridgeId,
                        Valid = Bool(root, "valid"), Reason = Text(root, "reason", 128),
                        ClearanceMeters = PositiveNumber(root, "clearance_m"),
                        RequiredClearanceMeters = PositiveNumber(root, "required_clearance_m"),
                        SuggestedPose = Pose(root, "suggested_pose", true) };
                    StrictJson.Enum(reply.Validation.Reason, "valid", "destination_blocked", "validation_unavailable");
                    if (reply.Validation.Valid != (reply.Validation.Reason == "valid") ||
                        (reply.Validation.Valid && (!reply.Validation.ClearanceMeters.HasValue ||
                        !reply.Validation.RequiredClearanceMeters.HasValue || reply.Validation.SuggestedPose != null ||
                        reply.Validation.ClearanceMeters + 1e-9 < reply.Validation.RequiredClearanceMeters)))
                        throw new SerializationException("Kết quả kiểm tra đích không nhất quán.");
                    break;
                case "traffic_geometry":
                    var geometry = new TrafficGeometryPage { GeometryId = Id(root, "geometry_id"),
                        Offset = Integer(root, "offset", 0, 128), Total = Integer(root, "total", 0, 128) };
                    var rectangles = Array(root, "zones").Elements().ToArray();
                    if (rectangles.Length > 4 || geometry.Offset + rectangles.Length > geometry.Total ||
                        Bool(root, "more") != (geometry.Offset + rectangles.Length < geometry.Total))
                        throw new SerializationException("Trang hình học giao thông không hợp lệ.");
                    geometry.Zones = rectangles.Select(item =>
                    {
                        Object(item); var rect = Array(item, "rect").Elements().ToArray();
                        if (rect.Length != 4) throw new SerializationException("Vùng giao thông cần 4 tọa độ.");
                        var zone = new TrafficZone { Id = RegionId(item, "id"), XMin = Coordinate(rect[0]), YMin = Coordinate(rect[1]),
                            XMax = Coordinate(rect[2]), YMax = Coordinate(rect[3]), State = "free" };
                        if (zone.XMin >= zone.XMax || zone.YMin >= zone.YMax) throw new SerializationException("Kích thước vùng không hợp lệ.");
                        return zone;
                    }).ToArray();
                    if (geometry.Zones.Select(z => z.Id).Distinct().Count() != geometry.Zones.Length)
                        throw new SerializationException("Trùng ID vùng hình học.");
                    reply.Geometry = geometry;
                    break;
                case "traffic_state":
                    var dynamicPage = new TrafficStatePage { GeometryId = Id(root, "geometry_id"), Revision = Id(root, "revision"),
                        Offset = Integer(root, "offset", 0, 128), Total = Integer(root, "total", 0, 128) };
                    var rows = Array(root, "zones").Elements().ToArray();
                    if (rows.Length > 8 || dynamicPage.Offset + rows.Length > dynamicPage.Total ||
                        Bool(root, "more") != (dynamicPage.Offset + rows.Length < dynamicPage.Total))
                        throw new SerializationException("Trang trạng thái giao thông không hợp lệ.");
                    dynamicPage.Snapshot = new TrafficSnapshot { Available = true, Enabled = Bool(root, "enabled"), State = Text(root, "state", 16),
                        Reason = Text(root, "reason", 128, true, true), WaitingFor = RegionId(root, "waiting_for", true),
                        BlockingRobot = Text(root, "blocking_robot", 64, true), WaitMilliseconds = StrictJson.Number(root, "wait_ms", false).Value,
                        GeometryId = dynamicPage.GeometryId, Revision = dynamicPage.Revision };
                    if(root.Element("wait_mode")!=null){
                        var t=dynamicPage.Snapshot;t.WaitMode=Text(root,"wait_mode",16);
                        StrictJson.Enum(t.WaitMode,"RUN","SLOW","WAIT","IDLE","UNKNOWN");
                        t.WaitId=Text(root,"wait_id",32,true);if(t.WaitId!=null)StrictJson.HexId(t.WaitId,"wait_id",false);
                        t.HoldCause=Text(root,"hold_cause",16);StrictJson.Enum(t.HoldCause,"none","wait","planning","source");
                        t.HoldMilliseconds=StrictJson.Number(root,"hold_ms",false).Value;
                        if(t.HoldMilliseconds<0||t.HoldMilliseconds>Int32.MaxValue)throw new SerializationException("Sai thời gian giữ xe.");
                    }
                    StrictJson.Enum(dynamicPage.Snapshot.State, "idle", "queued", "moving", "blocked", "unknown");
                    if (dynamicPage.Snapshot.WaitMilliseconds < 0 || dynamicPage.Snapshot.WaitMilliseconds > Int32.MaxValue)
                        throw new SerializationException("Thời gian chờ ngoài giới hạn.");
                    dynamicPage.Rows = rows.Select(item =>
                    {
                        if ((string)item.Attribute("type") != "array") throw new SerializationException("Cần mảng trạng thái vùng.");
                        var values = item.Elements().ToArray();
                        if (values.Length != 3) throw new SerializationException("Trạng thái vùng cần index, owner, state.");
                        // Tái dùng bộ đọc token nghiêm ngặt; không chấp nhận số thực hoặc chuỗi cho chỉ số.
                        var fields = new XElement("row", new XElement("index", values[0].Attributes(), values[0].Nodes()),
                            new XElement("owner", values[1].Attributes(), values[1].Nodes()),
                            new XElement("state", values[2].Attributes(), values[2].Nodes()));
                        var row = new TrafficStateRow { Index = Integer(fields, "index", 0, 127), Owner = Text(fields, "owner", 64, true), State = Text(fields, "state", 16) };
                        StrictJson.Enum(row.State, "reserved", "occupied", "unknown");
                        return row;
                    }).ToArray();
                    if (dynamicPage.Rows.Select(r => r.Index).Distinct().Count() != dynamicPage.Rows.Length)
                        throw new SerializationException("Trùng chỉ số trạng thái vùng.");
                    reply.TrafficState = dynamicPage;
                    break;
                // Xác thực từng trang: tối đa 4 vùng, hình chữ nhật có diện tích và ID không trùng.
                // Owned trong phản hồi chỉ gồm vùng của trang này; client hợp nhất qua toàn bộ trang.
                case "traffic_corridor":
                    var corridor = new TrafficCorridorPage { SnapshotId = Id(root, "snapshot_id"),
                        Offset = Integer(root, "offset", 0, 4096), Total = Integer(root, "total", 0, 4096) };
                    var corridorPoints = Array(root, "points").Elements().ToArray();
                    if (Text(root, "frame_id", 32) != "map" || corridorPoints.Length > 12 ||
                        corridor.Offset + corridorPoints.Length > corridor.Total ||
                        Bool(root, "more") != (corridor.Offset + corridorPoints.Length < corridor.Total))
                        throw new SerializationException("Trang dải quyền không hợp lệ.");
                    double radius = StrictJson.Number(root, "radius", false).Value;
                    if (radius < 0 || radius > 2 || corridor.Total > 0 && radius <= 0)
                        throw new SerializationException("Bán kính dải quyền không hợp lệ.");
                    corridor.Points = corridorPoints.Select(point =>
                    {
                        var values = point.Elements().ToArray();
                        if ((string)point.Attribute("type") != "array" || values.Length != 2)
                            throw new SerializationException("Điểm dải quyền cần x/y.");
                        return new PathPoint { X = Coordinate(values[0]), Y = Coordinate(values[1]) };
                    }).ToArray();
                    corridor.Snapshot = new TrafficSnapshot { Available = true, Enabled = Bool(root, "enabled"),
                        HasCorridor = true, SourceFresh = Bool(root, "source_fresh"), CorridorRadius = radius,
                        GeometryId = corridor.SnapshotId, Revision = corridor.SnapshotId,
                        State = Text(root, "state", 16), Reason = Text(root, "reason", 128, true, true),
                        WaitingFor = RegionId(root, "waiting_for", true), BlockingRobot = Text(root, "blocking_robot", 64, true),
                        WaitMilliseconds = Integer(root, "wait_ms", 0, Int32.MaxValue),
                        Owned = new string[0], Zones = new TrafficZone[0] };
                    StrictJson.Enum(corridor.Snapshot.State, "idle", "moving", "queued", "blocked", "yielding", "unknown");
                    reply.Corridor = corridor;
                    break;
                case "traffic":
                    var traffic = new TrafficSnapshot { Available = true, Enabled = Bool(root, "enabled"), State = Text(root, "state", 16),
                        Reason = Text(root, "reason", 128, true, true), WaitingFor = RegionId(root, "waiting_for", true),
                        BlockingRobot = Text(root, "blocking_robot", 64, true),
                        WaitMilliseconds = StrictJson.Number(root, "wait_ms", false).Value };
                    StrictJson.Enum(traffic.State, "idle", "queued", "moving", "blocked", "unknown");
                    if (traffic.WaitMilliseconds < 0 || traffic.WaitMilliseconds > Int32.MaxValue) throw new SerializationException("Thời gian chờ ngoài giới hạn.");
                    var owned = Array(root, "owned").Elements().ToArray();
                    if (owned.Length > 128) throw new SerializationException("Danh sách vùng sở hữu quá dài.");
                    traffic.Owned = owned.Select(item => RegionValue(item)).ToArray();
                    if (traffic.Owned.Distinct().Count() != traffic.Owned.Length) throw new SerializationException("Trùng vùng sở hữu.");
                    var zones = Array(root, "zones").Elements().ToArray();
                    int offset = Integer(root, "offset", 0, 128), total = Integer(root, "total", 0, 128);
                    if (zones.Length > 4 || offset + zones.Length > total) throw new SerializationException("Trang vùng giao thông không hợp lệ.");
                    traffic.Zones = zones.Select(item =>
                    {
                        Object(item);
                        var rect = Array(item, "rect").Elements().ToArray();
                        if (rect.Length != 4) throw new SerializationException("Vùng giao thông cần 4 tọa độ.");
                        var zone = new TrafficZone { Id = RegionId(item, "id"), XMin = Coordinate(rect[0]), YMin = Coordinate(rect[1]),
                            XMax = Coordinate(rect[2]), YMax = Coordinate(rect[3]), Owner = Text(item, "owner", 64, true), State = Text(item, "state", 16) };
                        StrictJson.Enum(zone.State, "free", "reserved", "occupied", "unknown");
                        if (zone.XMin >= zone.XMax || zone.YMin >= zone.YMax) throw new SerializationException("Kích thước vùng giao thông không hợp lệ.");
                        return zone;
                    }).ToArray();
                    if (traffic.Zones.Select(z => z.Id).Distinct().Count() != traffic.Zones.Length) throw new SerializationException("Trùng vùng giao thông.");
                    reply.Traffic = new TrafficPage { Snapshot = traffic, Offset = offset, Total = total };
                    break;
                // Danh mục tối đa 32 robot, từng phần tử phải là object và ID không được trùng.
                case "robots":
                    var robots = Array(root, "robots").Elements().ToArray();
                    if (robots.Length > 32) throw new SerializationException("Danh sách robot quá dài.");
                    reply.Robots = robots.Select(item =>
                    {
                        Object(item);
                        return new RobotInfo { Id = Text(item, "id", 64), Name = Text(item, "name", 128),
                            Namespace = Text(item, "namespace", 128, false, true), BaseFrame = Text(item, "base_frame", 128), Enabled = Bool(item, "enabled") };
                    }).ToArray();
                    if (reply.Robots.GroupBy(r => r.Id).Any(g => g.Count() > 1)) throw new SerializationException("Trùng robot_id.");
                    break;
                // lease_ms là thời hạn quyền gửi; seq_floor là mức sequence server đã tiêu thụ của client.
                // Bộ cờ can_* vẫn cần client kiểm tra độ mới và hạn lease trước khi bật thao tác trên UI.
                case "control_state":
                    reply.LeaseId = Id(root, "lease_id");
                    reply.LeaseMilliseconds = Integer(root, "lease_ms", 1, 10000);
                    reply.SequenceFloor = StrictJson.Integer(root, "seq_floor", false).Value;
                    if (reply.SequenceFloor < 0 || reply.SequenceFloor == Int64.MaxValue) throw new SerializationException("seq_floor không hợp lệ.");
                    var state = new ControlSnapshot { RobotId = reply.RobotId, BridgeId = reply.BridgeId,
                        CanNavigate = Bool(root, "can_navigate"), CanCancel = Bool(root, "can_cancel"), CanInitialize = Bool(root, "can_initialize"),
                        Reason = Text(root, "reason", 128, false, true), State = Text(root, "state", 32), Owner = Text(root, "owner", 16),
                        ActiveCommandId = Id(root, "active_command_id", true), LastCommandId = Id(root, "last_command_id", true),
                        GoalId = Id(root, "goal_id", true), Target = Pose(root, "target") };
                    StrictJson.Enum(state.Owner, "self", "external", "none", "unknown");
                    StrictJson.Enum(state.State, "unknown", "idle", "received", "accepted", "executing", "canceling", "succeeded", "canceled", "aborted", "rejected", "initializing");
                    // feedback có thể null; khi có thì thời gian/khoảng cách không âm, recoveries vừa số nguyên 32 bit.
                    var feedback = StrictJson.Field(root, "feedback", "object", true);
                    if (feedback != null)
                    {
                        long? recoveries = StrictJson.Integer(feedback, "recoveries", true);
                        if (recoveries < 0 || recoveries > Int32.MaxValue) throw new SerializationException("recoveries không hợp lệ.");
                        state.Feedback = new ControlFeedback { Distance = PositiveNumber(feedback, "distance"), Elapsed = PositiveNumber(feedback, "elapsed"),
                            Eta = PositiveNumber(feedback, "eta"), Recoveries = (int?)recoveries };
                    }
                    reply.State = state;
                    break;
                // UTC ở đây là mốc nhận phía WinForms; created_sim_time là mốc tạo lệnh trên đồng hồ mô phỏng ROS.
                case "command_state":
                    var command = StrictJson.Field(root, "command", "object");
                    var now = DateTime.UtcNow;
                    reply.Command = new ControlCommand { CommandId = Id(command, "id"), Kind = Text(command, "kind", 24), State = Text(command, "state", 24),
                        Reason = Text(command, "reason", 128, true, true), GoalId = Id(command, "goal_id", true), Target = Pose(command, "target"),
                        RobotId = reply.RobotId, BridgeId = reply.BridgeId, CreatedUtc = now, UpdatedUtc = now,
                        CreatedSimulationSeconds = PositiveNumber(command, "created_sim_time") };
                    StrictJson.Enum(reply.Command.Kind, "navigate", "cancel", "initial_pose", "warehouse_control", "factory_control", "fleet_reset");
                    StrictJson.Enum(reply.Command.State, "received", "accepted", "executing", "canceling", "succeeded", "canceled", "aborted", "rejected", "unknown");
                    break;
                // Mỗi trang và tổng đường có giới hạn; chỉ frame map với điểm [x,y] số hữu hạn được vẽ.
                case "path":
                    var page = new PathPage { PathId = Id(root, "path_id", true), GoalId = Id(root, "goal_id", true),
                        FrameId = Text(root, "frame_id", 32), State = Text(root, "state", 16), AgeMilliseconds = PositiveNumber(root, "age_ms"),
                        Total = Integer(root, "total", 0, 240), Offset = Integer(root, "offset", 0, 240) };
                    StrictJson.Enum(page.State, "fresh", "stale", "missing");
                    // Bridge cũ không có hai trường này vẫn dùng ngưỡng hình học 5 s.
                    if (root.Element("confirmation_state") != null || root.Element("confirmation_age_ms") != null)
                    {
                        page.ConfirmationState = Text(root, "confirmation_state", 16);
                        StrictJson.Enum(page.ConfirmationState, "current", "waiting", "unconfirmed");
                        page.ConfirmationAgeMilliseconds = PositiveNumber(root, "confirmation_age_ms");
                        if (page.ConfirmationState != "unconfirmed" &&
                            (page.State == "missing" || !page.ConfirmationAgeMilliseconds.HasValue))
                            throw new SerializationException("Thiếu xác nhận tuyến hiện hành.");
                    }
                    if (page.FrameId != "map") throw new SerializationException("Chỉ vẽ đường trong frame map.");
                    var points = Array(root, "points").Elements().ToArray();
                    if (points.Length > 12 || page.Offset + points.Length > page.Total) throw new SerializationException("Trang đường đi không hợp lệ.");
                    page.Points = points.Select(point =>
                    {
                        if ((string)point.Attribute("type") != "array") throw new SerializationException("Tọa độ đường cần array.");
                        var values = point.Elements().ToArray();
                        if (values.Length != 2) throw new SerializationException("Điểm đường cần x, y.");
                        return new PathPoint { X = Coordinate(values[0]), Y = Coordinate(values[1]) };
                    }).ToArray();
                    // missing không có ID/điểm; fresh hoặc stale phải có ID và tuổi để client tránh ghép dữ liệu vô danh.
                    if (page.State == "missing" && (page.PathId != null || page.Total != 0 || page.Offset != 0)) throw new SerializationException("Đường missing không được có điểm.");
                    if (page.State != "missing" && (page.PathId == null || !page.AgeMilliseconds.HasValue)) throw new SerializationException("Thiếu ID/tuổi đường đi.");
                    reply.Page = page;
                    break;
                default: throw new SerializationException("Loại phản hồi điều khiển không được hỗ trợ.");
            }
            return reply;
        }
        // Chặn NaN/vô cực và số ngoài giới hạn trước khi gửi; tên đích tối đa 64 byte, không phải 64 ký tự tiếng Việt.
        internal static void ValidatePose(double x, double y, double yaw, string label)
        {
            foreach (var number in new[] { x, y, yaw })
                if (Double.IsNaN(number) || Double.IsInfinity(number) || Math.Abs(number) > 10000)
                    throw new ArgumentException("Tọa độ/hướng phải là số hữu hạn trong giới hạn.");
            if (label != null && Encoding.UTF8.GetByteCount(label) > 64) throw new ArgumentException("Tên đích tối đa 64 byte UTF-8.");
        }
        // Sao chép các đối tượng mutable để ảnh chụp/sự kiện không sửa trực tiếp trạng thái giữ trong client.
        internal static MapPose Copy(MapPose pose)
        { return pose == null ? null : new MapPose { X = pose.X, Y = pose.Y, Yaw = pose.Yaw, Label = pose.Label }; }
        internal static TrafficSnapshot Copy(TrafficSnapshot traffic)
        {
            return traffic == null ? null : new TrafficSnapshot { Available = traffic.Available, Enabled = traffic.Enabled,
                IsFresh = traffic.IsFresh, State = traffic.State, Reason = traffic.Reason, WaitingFor = traffic.WaitingFor,
                BlockingRobot = traffic.BlockingRobot, GeometryId = traffic.GeometryId, Revision = traffic.Revision, WaitMilliseconds = traffic.WaitMilliseconds, AgeMilliseconds = traffic.AgeMilliseconds,
                WaitMode=traffic.WaitMode,WaitId=traffic.WaitId,HoldCause=traffic.HoldCause,HoldMilliseconds=traffic.HoldMilliseconds,
                HasCorridor = traffic.HasCorridor, SourceFresh = traffic.SourceFresh, CorridorRadius = traffic.CorridorRadius,
                Corridor = (traffic.Corridor ?? new PathPoint[0]).Select(p => new PathPoint { X = p.X, Y = p.Y }).ToArray(),
                Owned = (traffic.Owned ?? new string[0]).ToArray(), Zones = (traffic.Zones ?? new TrafficZone[0]).Select(z => new TrafficZone {
                    Id = z.Id, XMin = z.XMin, YMin = z.YMin, XMax = z.XMax, YMax = z.YMax, Owner = z.Owner, State = z.State }).ToArray() };
        }
        private static string RegionId(XElement root, string name, bool nullable = false)
        {
            string value = Text(root, name, 32, nullable);
            if (value != null && value.Any(c => !(c >= 'a' && c <= 'z' || c >= 'A' && c <= 'Z' || c >= '0' && c <= '9' || c == '_' || c == '-')))
                throw new SerializationException("ID vùng cần ký tự ASCII chữ, số, _ hoặc -.");
            return value;
        }
        private static string RegionValue(XElement item)
        {
            if ((string)item.Attribute("type") != "string") throw new SerializationException("ID vùng cần chuỗi.");
            string value = item.Value;
            if (value.Length < 1 || value.Length > 32 || value.Any(c => !(c >= 'a' && c <= 'z' || c >= 'A' && c <= 'Z' || c >= '0' && c <= '9' || c == '_' || c == '-')))
                throw new SerializationException("ID vùng không hợp lệ.");
            return value;
        }
        internal static ControlCommand Copy(ControlCommand command)
        {
            return command == null ? null : new ControlCommand { CommandId = command.CommandId, Kind = command.Kind, State = command.State,
                Reason = command.Reason, GoalId = command.GoalId, RobotId = command.RobotId, BridgeId = command.BridgeId, Target = Copy(command.Target),
                CreatedUtc = command.CreatedUtc, UpdatedUtc = command.UpdatedUtc, CreatedSimulationSeconds = command.CreatedSimulationSeconds };
        }
        // Pose cho phép null; lỗi giá trị đổi sang SerializationException để bộ nhận loại gói theo cùng đường xử lý.
        private static MapPose Pose(XElement root, string name, bool labelOptional = false)
        {
            var value = StrictJson.Field(root, name, "object", true); if (value == null) return null;
            var result = new MapPose { X = StrictJson.Number(value, "x", false).Value, Y = StrictJson.Number(value, "y", false).Value,
                Yaw = StrictJson.Number(value, "yaw", false).Value, Label = labelOptional && value.Element("label") == null ? null : Text(value, "label", 64, true, true) };
            try { ValidatePose(result.X, result.Y, result.Yaw, result.Label); }
            catch (ArgumentException error) { throw new SerializationException(error.Message); }
            return result;
        }
        // Chuẩn hóa UUID thành hex chữ thường giúp so sánh và ghép ID nhất quán với bridge Python.
        private static string Id(XElement root, string name, bool nullable = false)
        { var id = StrictJson.String(root, name, nullable); StrictJson.HexId(id, name, nullable); return id == null ? null : id.ToLowerInvariant(); }
        // Giới hạn chuỗi tính theo UTF-8 để khớp quy tắc kích thước giao thức cả với ký tự nhiều byte.
        private static string Text(XElement root, string name, int maximum, bool nullable = false, bool empty = false)
        {
            var value = StrictJson.String(root, name, nullable);
            if (value != null && ((!empty && value.Length == 0) || Encoding.UTF8.GetByteCount(value) > maximum)) throw new SerializationException("Độ dài không hợp lệ: " + name);
            return value;
        }
        // Đọc long trước để kiểm tra phạm vi an toàn rồi mới ép về int cho offset/kích thước/thời hạn.
        private static int Integer(XElement root, string name, int minimum, int maximum)
        {
            long value = StrictJson.Integer(root, name, false).Value;
            if (value < minimum || value > maximum) throw new SerializationException("Số nguyên ngoài giới hạn: " + name);
            return (int)value;
        }
        // Số tùy chọn phải không âm; boolean điều khiển phải có giá trị rõ ràng thay vì null.
        private static double? PositiveNumber(XElement root, string name)
        { var value = StrictJson.Number(root, name); if (value < 0) throw new SerializationException("Số âm: " + name); return value; }
        private static bool Bool(XElement root, string name)
        { var value = StrictJson.Boolean(root, name); if (!value.HasValue) throw new SerializationException("Boolean không được null: " + name); return value.Value; }
        // JSON array/object được kiểm tra theo token gốc; không nhận một chuỗi chứa nội dung giống JSON.
        private static XElement Array(XElement root, string name)
        {
            var value = root.Element(name);
            if (value == null || (string)value.Attribute("type") != "array") throw new SerializationException("Thiếu/sai array: " + name);
            return value;
        }
        private static void Object(XElement value)
        { if ((string)value.Attribute("type") != "object") throw new SerializationException("Cần JSON object."); }
        // Tọa độ từng phần tử [x,y] dùng invariant culture và giới hạn 1.000.000 để loại số lỗi/quá lớn.
        private static double Coordinate(XElement value)
        {
            double number;
            if ((string)value.Attribute("type") != "number" || value.HasElements || !Double.TryParse(value.Value, NumberStyles.Float, CultureInfo.InvariantCulture, out number) ||
                Double.IsNaN(number) || Double.IsInfinity(number) || Math.Abs(number) > 1000000) throw new SerializationException("Tọa độ đường không hợp lệ.");
            return number;
        }
    }
    #endregion

    #region PathAssembler · dữ liệu hoặc chức năng chuyên biệt
    // Bộ ghép chỉ trả đường hoàn chỉnh của cùng bridge/goal/path/total, không đưa trang lẻ ra giao diện.
    // Do not expose partial paths or combine points from different bridge/goal epochs.
    internal sealed class PathAssembler
    {
        internal string BridgeId, GoalId, PathId;
        internal int Total;
        private readonly List<PathPoint> points = new List<PathPoint>();
        internal int NextOffset { get { return points.Count; } }
        // Khi nhận diện đường đổi thì bắt đầu lại từ offset=0; mọi trang sau phải nối đúng số điểm đã có.
        internal PathPoint[] Add(string bridgeId, PathPage page)
        {
            // Có xác nhận mới: được tải cả hình học cũ để vẽ current/waiting/gray đúng trạng thái.
            if ((page.State != "fresh" && (page.ConfirmationState == null || page.State == "missing")) || page.PathId == null)
            { Reset(); return null; }
            bool same = BridgeId == bridgeId && GoalId == page.GoalId && PathId == page.PathId && Total == page.Total;
            if (!same)
            {
                Reset();
                if (page.Offset != 0) return null;
                BridgeId = bridgeId; GoalId = page.GoalId; PathId = page.PathId; Total = page.Total;
            }
            // Trang trùng hoặc bỏ qua khoảng offset không được nối, tránh hình đường có đoạn đứt/ghép sai.
            if (page.Offset != points.Count) return null;
            points.AddRange(page.Points);
            return points.Count == Total ? points.Select(p => new PathPoint { X = p.X, Y = p.Y }).ToArray() : null;
        }
        // Xóa cả ID lẫn các điểm đã ghép khi goal/bridge đổi hoặc đường không còn fresh.
        internal void Reset() { BridgeId = GoalId = PathId = null; Total = 0; points.Clear(); }
    }
    #endregion

    #region OperatorControlWire · dữ liệu hoặc chức năng chuyên biệt
    internal static class OperatorControlWire
    {
        static bool B(XElement r,string k)
        { var value=StrictJson.Boolean(r,k);if(!value.HasValue)throw new SerializationException("Thiếu boolean: "+k);return value.Value; }
        static int N(XElement r,string k,int max)
        { long value=StrictJson.Integer(r,k,false).Value;if(value<0 || value>max)throw new SerializationException("Số ngoài miền: "+k);return (int)value; }
        internal static OperatorControlState Parse(XElement root)
        {
            var s=new OperatorControlState {
                RobotId=StrictJson.String(root,"robot_id",false),BridgeId=StrictJson.String(root,"bridge_id",false),
                ControlMode=StrictJson.String(root,"control_mode",false),Owner=StrictJson.String(root,"owner",false),
                StopId=StrictJson.String(root,"stop_id",true),Reason=StrictJson.String(root,"reason",false),
                CanJog=B(root,"can_jog"),JogActive=B(root,"jog_active"),CanRelease=B(root,"can_release"),
                EmergencyStop=B(root,"emergency_stop"),AllStopped=B(root,"all_stopped"),
                StoppedCount=N(root,"stopped_count",32),TotalRobots=N(root,"total_robots",32),
                Revision=StrictJson.Integer(root,"revision",false).Value };
            s.CanReset=root.Element("can_reset")!=null && B(root,"can_reset");
            if(root.Element("control_epoch")!=null) {s.ControlEpoch=StrictJson.String(root,"control_epoch",false);StrictJson.HexId(s.ControlEpoch,"control_epoch",false);}
            StrictJson.HexId(s.BridgeId,"bridge_id",false);StrictJson.HexId(s.StopId,"stop_id",true);
            StrictJson.Enum(s.ControlMode,"auto","taking_over","manual");StrictJson.Enum(s.Owner,"self","external","none");
            if(s.TotalRobots<1 || s.StoppedCount>s.TotalRobots || s.Revision<0 ||
                (s.AllStopped && s.StoppedCount!=s.TotalRobots) || s.Reason.Length>128 ||
                (s.CanJog && (s.ControlMode!="manual" || s.Owner!="self" || s.EmergencyStop)) ||
                (s.CanRelease && (s.ControlMode!="manual" || s.Owner!="self" || s.EmergencyStop)) ||
                (s.CanReset && (!s.EmergencyStop || !s.AllStopped)))
                throw new SerializationException("Trạng thái tiếp quản/dừng toàn đội không nhất quán.");
            return s;
        }
    }
    #endregion

    #region FactoryWire · dữ liệu hoặc chức năng chuyên biệt
    internal static class FactoryWire
    {
        static long N(XElement r,string k,long max=9007199254740991)
        { long n=StrictJson.Integer(r,k,false).Value; if(n<0 || n>max) throw new SerializationException("Số nhà máy ngoài miền: "+k); return n; }
        static string T(XElement r,string k,int max=128,bool nullable=false)
        { string s=StrictJson.String(r,k,nullable); if(s!=null && s.Length>max) throw new SerializationException("Chuỗi nhà máy quá dài."); return s; }
        static string Id(XElement r,string k,bool nullable=false)
        { string s=T(r,k,32,nullable); StrictJson.HexId(s,k,nullable); return s; }
        static XElement[] A(XElement r,string k,int count)
        { var a=r.Element(k); if(a==null || (string)a.Attribute("type")!="array" || a.Elements().Count()!=count) throw new SerializationException("Mảng nhà máy không hợp lệ: "+k); return a.Elements().ToArray(); }
        static XElement Scalar(XElement e) { return new XElement("row",new XElement("v",e.Attributes(),e.Nodes())); }
        internal static FactorySnapshot State(XElement r)
        {
            var s=new FactorySnapshot {SessionId=Id(r,"session_id"),Revision=N(r,"revision"),LayoutRevision=T(r,"layout_revision",64),Mode=T(r,"mode",24),Status=T(r,"status"),Running=StrictJson.Boolean(r,"running").Value,FirstEvent=N(r,"first_event"),LastEvent=N(r,"last_event")};
            StrictJson.Enum(s.Mode,"manual","auto","pausing","paused","manual_pending","takeover");
            if(!Regex.IsMatch(s.LayoutRevision,"\\A[0-9a-f]{64}\\z") || s.FirstEvent>s.LastEvent) throw new SerializationException("Phiên nhà máy không hợp lệ.");
            s.Stations=A(r,"stations",8).Select(row=>
            {
                if((string)row.Attribute("type")!="array" || row.Elements().Count()!=7) throw new SerializationException("Trạm thiếu dữ liệu.");
                var v=row.Elements().Select(Scalar).ToArray();
                double remaining=StrictJson.Number(v[3],"v",false).Value;
                if(remaining<0 || remaining>600) throw new SerializationException("Thời gian trạm không hợp lệ.");
                return new FactoryStation {Input=(int)N(v[0],"v",2),Output=(int)N(v[1],"v",2),ProcessState=(int)N(v[2],"v",2),Remaining=remaining,Completed=N(v[4],"v"),ReservedIn=(int)N(v[5],"v",2),ReservedOut=(int)N(v[6],"v",2)};
            }).ToArray();
            var ids=r.Element("robot_ids");
            s.RobotIds=ids==null ? (string[])WarehouseWire.Robots.Clone() : ids.Elements().Select(e=>
            {
                if((string)e.Attribute("type")!="string")throw new SerializationException("ID robot phải là chuỗi.");
                return e.Value;
            }).ToArray();
            if(ids!=null && (string)ids.Attribute("type")!="array" || s.RobotIds.Length<3 || s.RobotIds.Length>5 ||
                s.RobotIds.Distinct().Count()!=s.RobotIds.Length || s.RobotIds.Any(id=>!ValidRobotId(id)))
                throw new SerializationException("Danh mục robot nhà máy không hợp lệ.");
            s.Cargo=A(r,"cargo",s.RobotIds.Length).Select(e=>(int)N(Scalar(e),"v",8)).ToArray();
            s.Totals=A(r,"totals",3).Select(e=>N(Scalar(e),"v")).ToArray();
            long stock=s.Stations.Sum(b=>b.Input+b.Output+(b.ProcessState>0 ? 1 : 0))+s.Cargo.Count(c=>c>0);
            if(s.Totals[0]-s.Totals[1]!=s.Totals[2] || stock!=s.Totals[2] || s.Stations.Any(b=>b.Input+b.ReservedIn>2 || b.ReservedOut>b.Output)) throw new SerializationException("Hàng/chỗ giữ trong nhà máy không cân bằng.");
            return s;
        }
        internal static bool ValidRobotId(string id)
        { return id!=null && Regex.IsMatch(id,@"\A[A-Za-z_][A-Za-z0-9_]{0,15}\z"); }
        internal static FactoryRobot Robot(XElement r)
        {
            var j=new FactoryRobot {SessionId=Id(r,"session_id"),Revision=N(r,"revision"),RobotId=T(r,"task_robot",16),TaskId=Id(r,"task_id",true),Phase=T(r,"phase",24),Source=T(r,"source",8,true),Destination=T(r,"destination",8,true),Station=T(r,"station",8,true),LegId=Id(r,"leg_id",true),Reason=T(r,"reason"),Role=T(r,"role",16),PendingRole=T(r,"pending_role",16,true),AssignmentRevision=N(r,"assignment_revision"),Step=(int)N(r,"step",1),CargoStage=(int)N(r,"cargo_stage",8),Suspended=StrictJson.Boolean(r,"suspended").Value};
            j.AssignedUtc=RealtimeStamp.Read(r,"assigned_utc_ms");
            StrictJson.Enum(j.Role,FactoryRoles.Codes); if(j.PendingRole!=null) StrictJson.Enum(j.PendingRole,FactoryRoles.Codes);
            if(r.Element("control_mode")!=null) {j.ControlMode=T(r,"control_mode",16);StrictJson.Enum(j.ControlMode,"auto","taking_over","manual");}
            StrictJson.Enum(j.Phase,"idle","request","travel","service","fault","canceling","operator_hold");
            if(r.Element("navigation_state")!=null || r.Element("navigation_reason")!=null)
            {
                j.NavigationState=T(r,"navigation_state",24);
                j.NavigationReason=T(r,"navigation_reason",64);
                StrictJson.Enum(j.NavigationState,"idle","travel","waiting_data","recovering","waiting_traffic","fault","canceling","arrived","unknown");
            }
            if(!ValidRobotId(j.RobotId) || (j.TaskId==null)!=(j.Source==null) || (j.TaskId==null)!=(j.Destination==null)) throw new SerializationException("Chuyến nhà máy không hợp lệ.");
            return j;
        }
    }
    #endregion

    internal static partial class WarehouseWire
    {
        #region WarehouseModels · khối chức năng
        internal static readonly string[] Robots = { "robot_1", "robot_2", "robot_3" };
        static string Text(XElement r, string k, int length = 128, bool nullable = false)
        { var s = StrictJson.String(r, k, nullable); if (s != null && s.Length > length) throw new SerializationException("Chuỗi quá dài: " + k); return s; }
        static string Id(XElement r, string k, bool nullable = false)
        { var s = Text(r, k, 32, nullable); StrictJson.HexId(s, k, nullable); return s; }
        static long Number(XElement r, string k, long max = 9007199254740991)
        { var n = StrictJson.Integer(r, k, false).Value; if (n < 0 || n > max) throw new SerializationException("Số ngoài miền: " + k); return n; }
        static XElement[] Array(XElement r, string k, int maximum)
        {
            var a = r.Element(k);
            if (a == null || (string)a.Attribute("type") != "array" || a.Elements().Count() > maximum)
                throw new SerializationException("Mảng không hợp lệ: " + k);
            return a.Elements().ToArray();
        }
        // Giải mã trang sự kiện sản xuất, kiểm tra thời gian/ID và thứ tự để tránh nhận dữ liệu không hợp lệ.
        internal static WarehouseEvents Events(XElement root, bool factory = false)
        {
            var result = new WarehouseEvents { SessionId = Id(root, "session_id"), FirstEvent = Number(root, "first_event"),
                LastEvent = Number(root, "last_event"), NextCursor = Number(root, "next_cursor") };
            result.Events = Array(root, "events", 2).Select(r =>
            {
                var e = new WarehouseEvent { Sequence = Number(r, "seq"), SimulationTime = StrictJson.Number(r, "time", false).Value,
                    Kind = Text(r, "kind", 32), RobotId = Text(r, "robot", 16), TaskId = Text(r, "task", 32),
                    Location = Text(r, "location", 16), Quantity = (int)Number(r, "quantity", Int32.MaxValue) };
                e.UtcTime=RealtimeStamp.Read(r,"utc_ms");
                e.StartedUtc=RealtimeStamp.Read(r,"start_utc_ms");
                if(r.Element("elapsed_ms")!=null)
                {
                    long? elapsed=StrictJson.Integer(r,"elapsed_ms",true);
                    if(elapsed<0 || elapsed>253402300799999L)throw new SerializationException("Thời lượng thực không hợp lệ.");
                    e.RealElapsedSeconds=elapsed.HasValue ? (double?)elapsed.Value/1000.0 : null;
                }
                long delta = StrictJson.Integer(r, "delta", false).Value;
                if (delta < -1 || delta > 16 || e.SimulationTime < 0) throw new SerializationException("Sự kiện kho ngoài miền.");
                if (e.RobotId.Length > 0 && (factory ? !FactoryWire.ValidRobotId(e.RobotId) : !Robots.Contains(e.RobotId))) throw new SerializationException("Sai robot sự kiện.");
                if (e.TaskId.Length > 0) StrictJson.HexId(e.TaskId, "task", false);
                e.Delta = (int)delta; return e;
            }).ToArray();
            if (result.Events.Zip(result.Events.Skip(1), (a, b) => b.Sequence <= a.Sequence).Any(x => x))
                throw new SerializationException("Sự kiện không tăng thứ tự.");
            return result;
        }
        #endregion

    }

}
