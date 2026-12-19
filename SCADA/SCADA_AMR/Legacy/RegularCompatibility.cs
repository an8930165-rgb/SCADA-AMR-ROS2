// Tương thích layout regular
// Các kiểu/hàm riêng cho kho kệ regular. Vẫn được biên dịch vì giao thức và API cũ có điểm nối dùng chung; không phải luồng chính khi chạy factory.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Linq;
using System.Runtime.Serialization;
using System.Text.RegularExpressions;
using System.Xml.Linq;
using System.Collections.Generic;
using System.Threading.Tasks;
using SCADA_AMR.Models;
using System.Drawing;
using System.Windows.Forms;
using System.Diagnostics;
using System.IO;
using System.Text;
using SCADA_AMR.Services;
using SCADA_AMR.Networking;

namespace SCADA_AMR.Models
{
    #region WarehouseSnapshot · dữ liệu hoặc chức năng chuyên biệt
    public sealed class WarehouseSnapshot
    {
        public string SessionId, LayoutRevision, Mode, Status;
        public long Revision, LastEvent, FirstEvent;
        public bool Running;
        public int[] Masks, Buffers, Cargo, ReservedIn, ReservedOut;
        public string[] CargoKinds;
        public long[] Totals;
        public WarehouseRobot[] Robots = new WarehouseRobot[0];
    }
    #endregion

    #region WarehouseRobot · dữ liệu hoặc chức năng chuyên biệt
    public sealed class WarehouseRobot
    {
        public string ControlMode;
        public string SessionId, RobotId, TaskId, Phase, Station, Shelf, LegId, Reason;
        public int Step, Load;
        public string Role, PendingRole, TaskRole, CargoKind;
        public long? AssignmentRevision;
        public bool SupportsRoles { get { return Role != null && AssignmentRevision.HasValue; } }
    }
    #endregion

    #region WarehouseRoles · dữ liệu hoặc chức năng chuyên biệt
    // Mã vai trò dùng chung với ROS; nhãn tiếng Việt chỉ phục vụ giao diện.
    public static class WarehouseRoles
    {
        internal static readonly string[] Codes = { "inbound", "supply", "outbound", "disabled" };
        public static string Name(string role)
        {
            switch (role)
            {
                case "inbound": return "Nhập kệ";
                case "supply": return "Cấp hàng đóng gói";
                case "outbound": return "Xuất hàng";
                case "disabled": return "Không nhận chuyến mới";
                default: return "Chưa có phân công";
            }
        }
    }
    #endregion

    internal static partial class WarehouseWire
    {
        #region WarehouseModels · khối chức năng
        internal static readonly string[] Shelves = { "A1", "B1", "C1", "D1", "A2", "B2", "C2", "D2" };
        static long[] Numbers(XElement r, string k, int count, long max)
        {
            var rows = Array(r, k, count); if (rows.Length != count) throw new SerializationException("Sai số phần tử: " + k);
            return rows.Select(v => Number(new XElement("row", new XElement("v", v.Attributes(), v.Nodes())), "v", max)).ToArray();
        }
        // Giải mã snapshot thành đối tượng dữ liệu, giữ các ràng buộc giao thức hiện tại.
        internal static WarehouseSnapshot State(XElement root)
        {
            var s = new WarehouseSnapshot { SessionId = Id(root, "session_id"), Revision = Number(root, "revision"),
                LayoutRevision = Text(root, "layout_revision", 64), Mode = Text(root, "mode", 24), Status = Text(root, "status"),
                Running = StrictJson.Boolean(root, "running").Value,
                Masks = Numbers(root, "masks", 8, 15).Select(n => (int)n).ToArray(),
                ReservedIn = Numbers(root, "reserved_in", 8, 4).Select(n => (int)n).ToArray(),
                ReservedOut = Numbers(root, "reserved_out", 8, 4).Select(n => (int)n).ToArray(),
                Buffers = Numbers(root, "buffers", 3, 64).Select(n => (int)n).ToArray(),
                Cargo = Numbers(root, "cargo", 3, 1).Select(n => (int)n).ToArray(),
                Totals = Numbers(root, "totals", 3, 9007199254740991),
                FirstEvent = Number(root, "first_event"), LastEvent = Number(root, "last_event") };
            StrictJson.Enum(s.Mode, "manual", "auto", "pausing", "paused", "manual_pending", "takeover");
            if (!Regex.IsMatch(s.LayoutRevision, "\\A[0-9a-f]{64}\\z") || s.Buffers[1] > 1 || s.FirstEvent > s.LastEvent)
                throw new SerializationException("Danh tính/số liệu kho không hợp lệ.");
            long stock = s.Masks.Sum(mask => Enumerable.Range(0, 4).Count(i => (mask & (1 << i)) != 0));
            if (stock + s.Cargo.Sum() + s.Buffers.Sum() != 16 + s.Totals[0] - s.Totals[1])
                throw new SerializationException("Tổng hàng không cân bằng.");
            if (root.Element("cargo_kinds") != null)
            {
                var kinds = Array(root,"cargo_kinds",3);
                if (kinds.Length != 3) throw new SerializationException("Sai số loại hàng.");
                s.CargoKinds = kinds.Select(v => Text(new XElement("row",new XElement("v",v.Attributes(),v.Nodes())),"v",8)).ToArray();
                for (int i=0;i<3;i++)
                {
                    StrictJson.Enum(s.CargoKinds[i],"none","raw","packed");
                    if ((s.CargoKinds[i] == "none") != (s.Cargo[i] == 0)) throw new SerializationException("Loại hàng không khớp tải.");
                }
            }
            return s;
        }
        internal static WarehouseRobot Robot(XElement root)
        {
            var r = new WarehouseRobot { SessionId = Id(root, "session_id"), RobotId = Text(root, "task_robot", 16),
                TaskId = Id(root, "task_id", true), Phase = Text(root, "phase", 24), Station = Text(root, "station", 16, true),
                Shelf = Text(root, "shelf", 2, true), LegId = Id(root, "leg_id", true), Reason = Text(root, "reason"),
                Step = (int)Number(root, "step", 2), Load = (int)Number(root, "load", 1) };
            StrictJson.Enum(r.Phase, "idle", "request", "travel", "service", "egress", "fault", "canceling", "operator_hold");
            if(root.Element("control_mode")!=null) {r.ControlMode=Text(root,"control_mode",16);StrictJson.Enum(r.ControlMode,"auto","taking_over","manual");}
            if (!Robots.Contains(r.RobotId) || r.Shelf != null && !Shelves.Contains(r.Shelf)) throw new SerializationException("Sai robot/kệ.");
            if (root.Element("role") != null)
            {
                r.Role = Text(root,"role",16); r.PendingRole = Text(root,"pending_role",16,true);
                r.TaskRole = Text(root,"task_role",16,true); r.CargoKind = Text(root,"cargo_kind",8);
                r.AssignmentRevision = Number(root,"assignment_revision");
                StrictJson.Enum(r.Role,WarehouseRoles.Codes);
                if (r.PendingRole != null) StrictJson.Enum(r.PendingRole,WarehouseRoles.Codes);
                if (r.TaskRole != null) StrictJson.Enum(r.TaskRole,"inbound","supply","outbound");
                StrictJson.Enum(r.CargoKind,"none","raw","packed");
                if ((r.CargoKind == "none") != (r.Load == 0) ||
                    (r.TaskRole == null) != (r.TaskId == null)) throw new SerializationException("Vai trò chuyến/loại hàng không khớp.");
            }
            // Backend cũ không có trường role: vẫn xem được, nhưng UI khóa nút gán vai trò.
            return r;
        }
        #endregion

    }

}

namespace SCADA_AMR.Networking
{
    public sealed partial class UdpControlClient
    {
        #region UdpControlClient.Warehouse · khối chức năng
        public async Task<WarehouseSnapshot> GetWarehouseAsync()
        {
            Session current; string bridge;
            lock (gate) { current = session; if (current == null || current.BridgeId == null) throw new InvalidOperationException("Chưa kết nối ROS."); bridge = current.BridgeId; }
            var first = (await Exchange(current, NewRequest(current, "get_warehouse_state")).ConfigureAwait(false)).Warehouse;
            if (first == null) throw new InvalidOperationException("Chưa có dữ liệu kho.");
            var robots = new List<WarehouseRobot>();
            for (int i = 0; i < 3; i++)
            {
                var q = NewRequest(current, "get_warehouse_robot"); q.SimulationSession = first.SessionId; q.Offset = i;
                var row = (await Exchange(current, q).ConfigureAwait(false)).WarehouseRobot;
                if (row == null || row.SessionId != first.SessionId || row.RobotId != WarehouseWire.Robots[i]) throw new InvalidOperationException("Phiên kho thay đổi.");
                robots.Add(row);
            }
            lock (gate) EnsureEpoch(current, bridge);
            first.Robots = robots.ToArray(); return first;
        }
        public async Task<WarehouseEvents> GetWarehouseEventsAsync(string simulationSession, long cursor)
        {
            Session current; string bridge;
            lock (gate) { current = session; if (current == null) throw new InvalidOperationException("Chưa kết nối ROS."); bridge = current.BridgeId; }
            var q = NewRequest(current, "get_warehouse_events"); q.SimulationSession = simulationSession; q.EventCursor = cursor;
            var reply = await Exchange(current, q).ConfigureAwait(false);
            lock (gate) EnsureEpoch(current, bridge);
            if (reply.WarehouseEvents == null || reply.WarehouseEvents.SessionId != simulationSession) throw new InvalidOperationException("Phiên kho thay đổi.");
            return reply.WarehouseEvents;
        }
        public async Task<ControlCommand> WarehouseControlAsync(string simulationSession, string action, string role = null, long? assignmentRevision = null)
        {
            if (action == "assign_role")
            {
                if (Array.IndexOf(WarehouseRoles.Codes,role) < 0 || !assignmentRevision.HasValue || assignmentRevision < 0)
                    throw new ArgumentException("Thiếu vai trò hoặc phiên bản phân công hợp lệ.");
            }
            else if (role != null || assignmentRevision.HasValue) throw new ArgumentException("Vai trò chỉ gửi trong lệnh phân công.");
            Session current; ControlRequest q; string bridge;
            lock (gate)
            {
                current = session; var state = MakeSnapshot(current, current != null);
                if (current == null || !state.IsFresh || !state.LayoutMatches || current.LeaseId == null ||
                    Milliseconds(current.LeaseAt) >= current.LeaseMilliseconds - 250)
                    throw new InvalidOperationException("Chưa có quyền điều khiển kho còn mới.");
                if (current.MutationBusy) throw new InvalidOperationException("Đang xác nhận lệnh trước.");
                current.MutationBusy = true;
                bridge = current.BridgeId; q = NewRequest(current, "warehouse_control");
                q.SimulationSession = simulationSession; q.Action = action;
                q.WarehouseRole = role; q.AssignmentRevision = assignmentRevision;
                q.BridgeId = bridge; q.LeaseId = current.LeaseId;
                q.CommandId = Guid.NewGuid().ToString("N"); q.CommandSequence = checked(++highestSequence);
            }
            // Retry giữ nguyên command_id/sequence/lease; backend chống thực hiện lặp.
            try
            {
            var encoded = q.Serialize(); Exception last = null;
            for (int attempt = 0; attempt < 3; attempt++)
            {
                try
                {
                    var reply = await Exchange(current, q, encoded).ConfigureAwait(false);
                    lock (gate) EnsureEpoch(current, bridge);
                    if (reply.Command == null) throw new InvalidOperationException("Thiếu kết quả điều khiển kho.");
                    if (reply.Command.State == "rejected") throw new InvalidOperationException(reply.Command.Reason);
                    return reply.Command;
                }
                catch (TimeoutException e) { last = e; }
            }
            throw new TimeoutException("Chưa xác nhận lệnh kho; kiểm tra trạng thái trước khi thử lại.", last);
            }
            finally { lock (gate) current.MutationBusy = false; }
        }
        #endregion

    }

}

namespace SCADA_AMR.Controls
{
    public sealed partial class WarehouseMapControl
    {
        #region Khối C · Hàng đang chở và trạng thái tải trên biểu tượng robot
        public void SetWarehouseInventory(WarehouseSnapshot state, bool fresh)
        {
            string key = state == null ? null : state.SessionId+":"+state.Revision;
            if (key == warehouseInventoryKey && warehouseInventoryFresh == fresh) return;
            if (key != warehouseInventoryKey)
            {
                warehouseMasks = state == null ? null : (int[])state.Masks.Clone();
                warehouseCargo = state == null ? null : (int[])state.Cargo.Clone();
                warehouseCargoRobotIds = state == null ? null : (string[])WarehouseWire.Robots.Clone();
                warehouseCargoKinds = state == null || state.CargoKinds == null ? null : (string[])state.CargoKinds.Clone();
            }
            warehouseInventoryKey = key; warehouseInventoryFresh = fresh;
            Invalidate();
        }
        private void DrawWarehouseInventory(Graphics g)
        {
            if (warehouseMasks == null || layout == null) return;
            foreach (var shelf in layout.Features.Where(f => f.Role == "shelf"))
            {
                int index = Array.IndexOf(WarehouseWire.Shelves, shelf.Label);
                if (index < 0) continue;
                int mask = warehouseMasks[index];
                for (int slot = 0; slot < 4; slot++)
                {
                    double x0 = -shelf.Width/2 + (slot%2)*shelf.Width/2+.018;
                    double y0 = -shelf.Height/2 + (slot/2)*shelf.Height/2+.018;
                    double x1 = x0+shelf.Width/2-.036, y1 = y0+shelf.Height/2-.036;
                    Color color = (mask & (1 << slot)) != 0 ? Color.FromArgb(79, 163, 94) : Color.FromArgb(205, 170, 126);
                    if (!warehouseInventoryFresh) color = Color.FromArgb(150, 156, 147);
                    var points = new[] { FeaturePoint(shelf, x0, y0), FeaturePoint(shelf, x1, y0), FeaturePoint(shelf, x1, y1), FeaturePoint(shelf, x0, y1) };
                    using (var brush = new SolidBrush(color)) g.FillPolygon(brush, points);
                    using (var pen = new Pen(Color.FromArgb(119, 83, 48), 1)) g.DrawPolygon(pen, points);
                }
                int count = Enumerable.Range(0, 4).Count(i => (mask & (1 << i)) != 0);
                DrawCenteredLabel(g, shelf.Label+" · "+count+"/4"+(warehouseInventoryFresh ? "" : " · cũ"),
                    Screen(shelf.X, shelf.Y), Color.FromArgb(56, 55, 40), Color.FromArgb(242, 229, 207),
                    (float)(shelf.Width*scale-6), 26, 9);
            }
        }
        #endregion

    }

}

namespace SCADA_AMR
{
    public partial class Form1
    {
        #region Khối B · Panel vận hành và các hàm trình bày dùng chung
        private void RenderPackingStatus(WarehouseSnapshot snapshot, bool fresh, bool regular)
        {
            if (packingStatusGroup == null) return;
            SetPackingLabels(false);
            packingStatusGroup.Visible = regular;
            string key = !regular || snapshot == null ? null : snapshot.SessionId+":"+snapshot.Revision;
            if (key != packingSnapshotKey)
            { packingCounts = key == null ? null : (int[])snapshot.Buffers.Clone(); packingSnapshotKey = key; }
            packingStatusGroup.Text = packingCounts == null ? "ĐÓNG GÓI · chờ dữ liệu"
                : fresh ? "TRẠNG THÁI ĐÓNG GÓI" : "ĐÓNG GÓI · dữ liệu cũ";
            packingStatusGroup.ForeColor = fresh ? Color.FromArgb(113,82,148) : Color.Gray;
            Color[] colors = { Color.FromArgb(218,178,45),Color.FromArgb(224,128,43),Color.FromArgb(79,163,94) };
            for (int i=0;i<3;i++)
            {
                packingCountLabels[i].Text = packingCounts == null ? "—" : packingCounts[i].ToString();
                packingCountLabels[i].ForeColor = fresh ? ForeColor : Color.Gray;
                packingColorBadges[i].BackColor = fresh ? colors[i] : Color.FromArgb(150,156,147);
            }
        }
        private void BuildInventoryTab()
        {
            var tab = new TabPage("Kiểm kê hàng hóa") { Name = "inventoryTab", BackColor = Color.White, Padding = new Padding(8) };
            mainTabs.TabPages.Add(tab);
            var layout = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = 5 };
            layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 54)); layout.RowStyles.Add(new RowStyle(SizeType.Percent, 32));
            layout.RowStyles.Add(new RowStyle(SizeType.Percent, 20)); layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 38)); layout.RowStyles.Add(new RowStyle(SizeType.Percent, 48));
            tab.Controls.Add(layout);
            inventorySummary = MakeLabel("Chưa đồng bộ dữ liệu kho regular.", "inventorySummary"); inventorySummary.Dock = DockStyle.Fill; layout.Controls.Add(inventorySummary, 0, 0);
            inventoryList = InventoryTable("inventoryList", new[] { "Kệ", "Số hàng / sức chứa", "Đang giữ chỗ nhập", "Đang giữ hàng lấy", "Chỗ trống còn dùng" });
            inventoryRobots = InventoryTable("inventoryRobots", new[] { "Robot / vai trò", "Tác vụ", "Chặng", "Trạm / kệ", "Đang chở", "Trạng thái" });
            inventoryRobots.Columns[0].Width=240; inventoryRobots.Columns[5].Width=340;
            inventoryEvents = InventoryTable("inventoryEvents", new[] { "STT", "Thời gian sim", "Loại", "Robot", "Vị trí", "Thay đổi", "Số lượng sau", "Tác vụ" });
            layout.Controls.Add(inventoryList, 0, 1); layout.Controls.Add(inventoryRobots, 0, 2); layout.Controls.Add(inventoryEvents, 0, 4);
            var tools = new FlowLayoutPanel { Dock = DockStyle.Fill, WrapContents = false };
            inventoryFilter = new ComboBox { Name = "inventoryFilter", Width = 180, DropDownStyle = ComboBoxStyle.DropDownList };
            inventoryFilter.Items.AddRange(new object[] { "Tất cả", "Nhập", "Xuất", "Đóng gói", "Hệ thống" }); inventoryFilter.SelectedIndex = 0;
            inventoryFilter.SelectedIndexChanged += (s, e) => RenderInventoryEvents();
            var export = ExcelButton("Xuất sản xuất", "exportInventoryButton", 180);
            export.Click += (s, e) => ExportInventory();
            tools.Controls.Add(inventoryFilter); tools.Controls.Add(export); layout.Controls.Add(tools, 0, 3);
        }
        private static ListView InventoryTable(string name, string[] columns)
        {
            var list = new ListView { Name = name, Dock = DockStyle.Fill, View = View.Details, FullRowSelect = true, GridLines = true, ShowItemToolTips = false };
            foreach (string column in columns) list.Columns.Add(column, column.Length > 18 ? 190 : 140);
            return list;
        }
        private async Task PollWarehouse(UdpControlClient client)
        {
            warehousePolling = true;
            try
            {
                var snapshot = await client.GetWarehouseAsync();
                if (closing || loadedLayout == null || snapshot.LayoutRevision != loadedLayout.Revision) return;
                if (warehouseSession == snapshot.SessionId && warehouseSnapshot != null && snapshot.Revision < warehouseSnapshot.Revision) return;
                if (warehouseSession != snapshot.SessionId)
                {
                    warehouseSession = snapshot.SessionId; warehouseCursor = 0; warehouseLog.Clear();
                    renderedWarehouseRevision = -1; RenderInventoryEvents();
                }
                warehouseSnapshot = snapshot; warehouseAt = Stopwatch.GetTimestamp(); RenderWarehouse();
                // Mỗi trang nhỏ; dừng sau bốn trang để không chiếm hết băng thông telemetry.
                bool changed = false;
                for (int page = 0; page < 4 && warehouseCursor < snapshot.LastEvent; page++)
                {
                    var events = await client.GetWarehouseEventsAsync(snapshot.SessionId, warehouseCursor);
                    if (closing || warehouseSession != events.SessionId) return;
                    if (events.FirstEvent > warehouseCursor+1) AddEvent("WARN", "Nhật ký kho vượt cửa sổ 2000 sự kiện; tải từ sự kiện " + events.FirstEvent);
                    foreach (var entry in events.Events) if (entry.Sequence > warehouseCursor) warehouseLog.Add(entry);
                    warehouseCursor = events.NextCursor;
                    while (warehouseLog.Count > 2000) warehouseLog.RemoveAt(0);
                    changed = true;
                }
                if (changed) RenderInventoryEvents();
            }
            catch (Exception error) { if (!closing) hints.SetToolTip(autoStateLabel, "Chưa đồng bộ kho: " + error.Message); }
            finally { warehousePolling = false; }
        }
        private static int CountMask(int mask) { int n = 0; for (int i = 0; i < 4; i++) if ((mask & (1 << i)) != 0) n++; return n; }
        private void RenderInventoryEvents()
        {
            if (inventoryEvents == null) return;
            string filter = inventoryFilter.Text;
            inventoryEvents.BeginUpdate(); inventoryEvents.Items.Clear();
            foreach (var e in warehouseLog.AsEnumerable().Reverse())
            {
                bool import = e.Kind == "receive" || e.Kind == "shelf_in";
                bool export = e.Kind == "export" || e.Kind == "shelf_out";
                bool pack = e.Kind.StartsWith("pack");
                if (filter == "Nhập" && !import || filter == "Xuất" && !export || filter == "Đóng gói" && !pack || filter == "Hệ thống" && (import || export || pack)) continue;
                inventoryEvents.Items.Add(new ListViewItem(new[] { e.Sequence.ToString(), e.SimulationTime.ToString("0.0"), EventText(e.Kind), e.RobotId, e.Kind.StartsWith("role_") ? WarehouseRoles.Name(e.Location) : e.Location, e.Delta.ToString("+0;-0;0"), e.Quantity.ToString(), e.TaskId }));
            }
            inventoryEvents.EndUpdate();
        }
        private async void ExportInventory()
        {
            var sheet=new ReportSheet{Name="Kiểm kê",Title="BÁO CÁO KIỂM KÊ KHO",Scope="Dữ liệu kho regular · Nhật ký hiện đang lưu trên SCADA",Headers=new[]{"STT","Thời gian mô phỏng (s)","Sự kiện","Robot","Vị trí","Thay đổi","Số lượng sau"}};
            int i=0;foreach(var e in warehouseLog)sheet.Rows.Add(new object[]{++i,e.SimulationTime,EventText(e.Kind),e.RobotId,e.Location,e.Delta,e.Quantity});
            await ExportReport("San_xuat_kho",sheet);
        }
        #endregion

    }

}
