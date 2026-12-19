// 16 · Vẽ bản đồ và robot
// WarehouseMapControl giữ tên lớp cũ. Các khối dưới xử lý pan/zoom, đường dự kiến, dải quyền, công đoạn và biểu tượng hàng đang chở.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Drawing;
using System.Linq;
using SCADA_AMR.Models;
using System.Windows.Forms;
using System.Collections.Generic;
using System.Drawing.Drawing2D;

namespace SCADA_AMR.Controls
{

    // Vẽ theo mét của hệ map ROS, với +X sang phải và +Y lên trên; màn hình Windows có Y hướng xuống.
    public sealed partial class WarehouseMapControl : Control
    {
        #region Khối B · Vẽ công đoạn nhà máy và dữ liệu sản xuất
        // Chỉ tô sàn phục vụ IN/OUT/Q. Các máy vẫn là vật cản và giữ màu cũ.
        // Suy hình chữ nhật từ catalog đang nạp để không đổi tọa độ hay hash map.
        private void DrawFactoryServiceAreas(Graphics g)
        {
            if(layout==null || !layout.Features.Any(f=>f.Id.StartsWith("factory_road_")))return;
            foreach(var machine in layout.Features.Where(f=>f.Role=="machine"))
            {
                string station=machine.Id.Substring(machine.Id.Length-2);
                var members=layout.Features.Where(f=>f.Id=="IN_"+station || f.Id=="OUT_"+station ||
                    f.Id=="Q"+station || f.Id=="buffer_IN_"+station || f.Id=="buffer_OUT_"+station).ToArray();
                if(members.Length==0)continue;
                var corners=members.SelectMany(f=>f.Corners()).ToArray();
                double bottom=corners.Min(p=>p.Y)-.125,top=corners.Max(p=>p.Y)+.10;
                double left=machine.X-machine.Width/2-.2,right=machine.X+machine.Width/2+.2;
                var a=Screen(left,top);var b=Screen(right,bottom);
                var area=RectangleF.FromLTRB(a.X,a.Y,b.X,b.Y);
                using(var fill=new SolidBrush(Color.FromArgb(237,243,247)))g.FillRectangle(fill,area);
                using(var edge=new Pen(Color.FromArgb(199,211,221),1f))g.DrawRectangle(edge,area.X,area.Y,area.Width,area.Height);
            }
        }
        private FactorySnapshot factoryInventory;
        private string factoryInventoryKey;
        private bool factoryInventoryFresh;
        public void SetFactoryInventory(FactorySnapshot state,bool fresh)
        {
            string key=state==null ? null : state.SessionId+":"+state.Revision+":"+String.Join(",",state.Stations.Select(b=>b.Remaining.ToString("0")));
            if(key==factoryInventoryKey && fresh==factoryInventoryFresh)return;
            factoryInventory=state;factoryInventoryKey=key;factoryInventoryFresh=fresh;
            if(state!=null)
            {
                warehouseCargoRobotIds=(string[])(state.RobotIds ?? WarehouseWire.Robots).Clone();
                warehouseMasks=null;warehouseCargo=state.Cargo.Select(stage=>stage>0 ? 1 : 0).ToArray();
                warehouseCargoKinds=state.Cargo.Select(stage=>stage==0 ? "none" : stage==8 ? "packed" : "raw").ToArray();
                warehouseInventoryFresh=fresh;
            }
            Invalidate();
        }
        // Tên hai dòng vẫn đọc được khi vừa khung toàn bộ nhà máy.
        private void DrawFactoryMachineTitle(Graphics g,WarehouseFeature feature,Color fill)
        {
            int index;if(!Int32.TryParse(feature.Id.Substring(feature.Id.Length-2),out index) || index<1 || index>8)return;
            string[] names={"01. KHO\nNGUYÊN LIỆU","02. CẮT PHÔI","03. GIA CÔNG\nCNC","04. MÀI / TẨY\nBA VIA","05. RỬA / SẤY","06. LẮP RÁP","07. KIỂM TRA\nCHẤT LƯỢNG","08. ĐÓNG GÓI\nTHÀNH PHẨM"};
            DrawCenteredLabel(g,names[index-1],Screen(feature.X,feature.Y+feature.Height*.30),Color.FromArgb(27,62,92),fill,(float)(feature.Width*scale-4),34,7.5f);
        }
        private void DrawFactoryInventory(Graphics g)
        {
            if(factoryInventory==null || layout==null)return;
            foreach(var feature in layout.Features.Where(f=>f.Role=="buffer"))
            {
                int station;
                if(!Int32.TryParse(feature.Id.Substring(feature.Id.Length-2),out station) || station<1 || station>8)continue;
                var b=factoryInventory.Stations[station-1];bool incoming=feature.Id.StartsWith("buffer_IN_");
                int count=incoming ? b.Input : b.Output,reserved=incoming ? b.ReservedIn : b.ReservedOut;
                for(int i=0;i<2;i++)
                {
                    double x0=-feature.Width/2+i*feature.Width/2+.015,y0=-feature.Height/2+.015;
                    double x1=x0+feature.Width/2-.03,y1=feature.Height/2-.015;
                    var polygon=new[]{FeaturePoint(feature,x0,y0),FeaturePoint(feature,x1,y0),FeaturePoint(feature,x1,y1),FeaturePoint(feature,x0,y1)};
                    Color color=!factoryInventoryFresh ? Color.Silver : i<count ? Color.FromArgb(69,169,111) : Color.FromArgb(220,213,190);
                    using(var fill=new SolidBrush(color))g.FillPolygon(fill,polygon);
                    using(var pen=new Pen(factoryInventoryFresh && reserved>0 && (incoming ? i>=count && i<count+reserved : i<reserved) ? Color.DarkOrange : Color.FromArgb(103,112,118),reserved>0 ? 2f : 1f))g.DrawPolygon(pen,polygon);
                }
            }
            foreach(var feature in layout.Features.Where(f=>f.Role=="machine"))
            {
                int index;
                if(!Int32.TryParse(feature.Id.Substring(feature.Id.Length-2),out index) || index<1 || index>8)continue;
                var station=factoryInventory.Stations[index-1];
                // Vẽ đúng một ô vuông: nền tô một lần, số giây vẽ trực tiếp bên trong.
                // Không dùng DrawCenteredLabel vì hàm đó tạo thêm một nền nhãn chồng lên ô.
                Color statusColor=!factoryInventoryFresh ? Color.Gray : station.ProcessState==1 ? Color.RoyalBlue : Color.SeaGreen;
                PointF center=Screen(feature.X,feature.Y-feature.Height*.30);
                float side=Math.Max(1,Math.Min(28*g.DpiX/96f,(float)(feature.Width*scale-12)));
                var badge=new RectangleF(center.X-side/2,center.Y-side/2,side,side);
                using(var fill=new SolidBrush(statusColor))g.FillRectangle(fill,badge);
                if(factoryInventoryFresh && station.ProcessState==1)
                {
                    string countdown=Math.Ceiling(Math.Max(0,station.Remaining)).ToString(System.Globalization.CultureInfo.InvariantCulture)+"s";
                    using(var font=new Font("Segoe UI",8.5f,FontStyle.Bold))
                        TextRenderer.DrawText(g,countdown,font,Rectangle.Round(badge),Color.White,
                            TextFormatFlags.HorizontalCenter|TextFormatFlags.VerticalCenter|TextFormatFlags.SingleLine|TextFormatFlags.NoPadding|TextFormatFlags.NoPrefix|TextFormatFlags.PreserveGraphicsClipping);
                }
            }
        }

        #endregion

        #region Khối C · Hàng đang chở và trạng thái tải trên biểu tượng robot
        private int[] warehouseMasks, warehouseCargo;
        private string[] warehouseCargoRobotIds;
        private string[] warehouseCargoKinds;
        private float cargoIconScale = 1f;
        private string warehouseInventoryKey;
        private bool warehouseInventoryFresh;
        // Ghép hàng theo roster của snapshot; factory có thể có 3, 4 hoặc 5 robot.
        public int? GetRobotCargo(string id)
        {
            int index = Array.IndexOf(warehouseCargoRobotIds ?? WarehouseWire.Robots, id);
            return warehouseCargo == null || index < 0 || index >= warehouseCargo.Length ? (int?)null : warehouseCargo[index];
        }
        public bool IsRobotCargoFresh(string id)
        {
            RobotLayer layer;
            return GetRobotCargo(id).HasValue && warehouseInventoryFresh &&
                robotLayers.TryGetValue(id, out layer) && layer.Fresh;
        }
        public string GetRobotCargoText(string id)
        {
            int? cargo = GetRobotCargo(id);
            if (!cargo.HasValue) return "Chưa có dữ liệu tải hàng";
            int index = Array.IndexOf(warehouseCargoRobotIds ?? WarehouseWire.Robots,id);
            string kind = warehouseCargoKinds == null || index < 0 ? null : warehouseCargoKinds[index];
            // Loại hàng theo hàng thực tế, không suy ra từ tên hoặc vai trò mới đang chờ của robot.
            string text = cargo.Value == 0 ? "Không mang hàng" : kind == "packed"
                ? "Đang mang 1 kiện hàng đã đóng gói" : "Đang mang 1 kiện hàng";
            return text + (IsRobotCargoFresh(id) ? "" : " · dữ liệu cũ");
        }
        // Factory: màu thân biểu thị tải hàng; bảng màu theo ID vẫn dành cho Trend/dải quyền.
        private bool FactoryPresentation
        {
            get { return layout != null && layout.Features.Any(f => f.Id.StartsWith("factory_road_")); }
        }
        // Chỉ rút gọn nhãn trên canvas; ID giao tiếp và dữ liệu vẫn là robot_1, robot_2...
        private string RobotMapLabel(string id)
        {
            int number;
            if(FactoryPresentation && id!=null && id.StartsWith("robot_") && Int32.TryParse(id.Substring(6),out number) && number>0)
                return "("+number.ToString(System.Globalization.CultureInfo.InvariantCulture)+")";
            return id;
        }
        private Color RobotBodyColor(string id, bool poseFresh)
        {
            if (!poseFresh) return Color.Gray;
            if (!FactoryPresentation) return RobotColor(id);
            // Chưa có snapshot hàng mới không được tự suy ra robot đang trống.
            if (!IsRobotCargoFresh(id)) return Color.Gray;
            return GetRobotCargo(id).Value > 0 ? Color.FromArgb(211, 64, 64) : Color.FromArgb(37, 151, 87);
        }
        private RectangleF CargoBadgeRectangle(PointF position, float radius, double yaw)
        {
            // Đặt phía trên, ngược phía mũi tên; không che thân, hướng hoặc nhãn robot.
            float size = 18f * cargoIconScale;
            float side = Math.Cos(yaw) >= 0 ? -1 : 1;
            return new RectangleF(position.X+side*(radius+size*.65f)-size/2,
                position.Y-radius-size*1.1f, size, size);
        }
        // Vẽ biểu tượng hàng theo snapshot đã xác nhận; dữ liệu cũ được phân biệt bằng trạng thái hiển thị.
        private void DrawRobotCargo(Graphics g, string id, PointF position, float radius, double yaw)
        {
            if (FactoryPresentation) return; // Factory dùng màu thân, không vẽ icon thùng hàng.
            int? cargo = GetRobotCargo(id);
            if (!cargo.HasValue) return;
            bool fresh = IsRobotCargoFresh(id);
            if (cargo.Value == 0 && fresh) return;
            RectangleF r = CargoBadgeRectangle(position, radius, yaw);
            if (!fresh && cargo.Value == 0)
            {
                // Số 0 cũ không chứng minh xe hiện đang trống: đánh dấu chưa xác minh.
                using (var fill = new SolidBrush(Color.FromArgb(245,247,249))) g.FillEllipse(fill,r);
                using (var edge = new Pen(Color.Gray,1.3f)) g.DrawEllipse(edge,r);
                TextRenderer.DrawText(g,"?",Font,Rectangle.Round(r),Color.Gray,
                    TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPadding);
                return;
            }
            var top = new[] { new PointF(r.Left,r.Top+r.Height*.27f),
                new PointF(r.Left+r.Width/2,r.Top), new PointF(r.Right,r.Top+r.Height*.27f),
                new PointF(r.Left+r.Width/2,r.Top+r.Height*.54f) };
            var left = new[] { top[0],top[3],new PointF(top[3].X,r.Bottom),new PointF(r.Left,r.Bottom-r.Height*.27f) };
            var right = new[] { top[3],top[2],new PointF(r.Right,r.Bottom-r.Height*.27f),left[2] };
            Color edgeColor = fresh ? Color.FromArgb(114,76,32) : Color.FromArgb(105,113,122);
            using (var halo = new Pen(Color.FromArgb(240,255,255,255),4f))
                g.DrawPolygon(halo,new[] { top[0],top[1],top[2],right[2],left[2],left[3] });
            Color[] faces = fresh ? new[] { Color.FromArgb(243,207,139),Color.FromArgb(198,139,69),Color.FromArgb(224,172,100) }
                : new[] { Color.FromArgb(202,207,212),Color.FromArgb(151,158,165),Color.FromArgb(179,185,191) };
            PointF[][] shapes = { top,left,right };
            using (var pen = new Pen(edgeColor,1.2f))
                for (int i=0;i<3;i++)
                { using (var brush = new SolidBrush(faces[i])) g.FillPolygon(brush,shapes[i]); g.DrawPolygon(pen,shapes[i]); }
        }
        private string RobotCargoHover(Point location)
        {
            foreach (var pair in robotLayers.OrderByDescending(p => p.Key == RobotId))
            {
                var layer = pair.Value;
                if (!layer.X.HasValue || !layer.Y.HasValue || !layer.Yaw.HasValue) continue;
                PointF p = Screen(layer.X.Value,layer.Y.Value);
                float radius = (float)Math.Max(7,.14*scale);
                bool body = Math.Pow(location.X-p.X,2)+Math.Pow(location.Y-p.Y,2) <= radius*radius;
                int? cargo = GetRobotCargo(pair.Key);
                bool badge = !FactoryPresentation && cargo.HasValue && (cargo.Value == 1 || !IsRobotCargoFresh(pair.Key)) &&
                    CargoBadgeRectangle(p,radius,layer.Yaw.Value).Contains(location);
                if (body || badge) return RobotMapLabel(pair.Key)+String.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "\nX = {0:0.00} m · Y = {1:0.00} m\nHướng = {2:0.0}°",layer.X.Value,layer.Y.Value,layer.Yaw.Value*180/Math.PI)+
                    "\n"+(layer.Fresh ? "Vị trí hợp lệ" : "Dữ liệu vị trí cũ")+"\n"+GetRobotCargoText(pair.Key);
            }
            return null;
        }
        #endregion

        #region Khối A · Canvas, tọa độ, robot, đường đi và dải quyền
        private WarehouseMap map;
        private WarehouseLayout layout;
        private readonly ToolTip mapTooltip = new ToolTip { InitialDelay = 350, ReshowDelay = 100, AutoPopDelay = 5000 };
        private string hoverText;
        public WarehouseLayout Floorplan { get { return layout; } }
        // Vệt lưu các vị trí đã nhận; phần tử null ngăn nối hai đoạn khi mất dữ liệu hoặc đổi phiên.
        // Tuyến gốc được cache nguyên vẹn. Con trỏ chỉ dùng để cắt hình vẽ,
        // không gửi goal, không đổi đường Nav2 hay quyền di chuyển.
        private sealed class PathProgress
        {
            private double cursor, limit;
            private double? lastX, lastY;
            internal void Reset() { cursor=limit=0;lastX=lastY=null; }
            internal void Advance(PathPoint[] points, double x, double y)
            {
                if(points.Length<2 || lastX==x && lastY==y)return;
                bool first=!lastX.HasValue;
                // Giới hạn tiến theo quãng xe thực đã di chuyển để không
                // nhảy sang nhánh tương lai ở tuyến vòng/giao nhau.
                double allowed=first ? (Distance(x,y,points[0].X,points[0].Y)<=.45 ? .9 : Double.PositiveInfinity)
                    : limit+1.5*Distance(x,y,lastX.Value,lastY.Value);
                double arc=0,best=Double.PositiveInfinity,position=cursor;
                for(int i=1;i<points.Length;i++)
                {
                    var a=points[i-1];var b=points[i];
                    double dx=b.X-a.X,dy=b.Y-a.Y,len=Math.Sqrt(dx*dx+dy*dy);
                    if(len>1e-9 && arc+len>=cursor && arc<=allowed)
                    {
                        double low=Math.Max(0,(cursor-arc)/len),high=Math.Min(1,(allowed-arc)/len);
                        double t=Math.Max(low,Math.Min(high,((x-a.X)*dx+(y-a.Y)*dy)/(len*len)));
                        double d=Distance(x,y,a.X+t*dx,a.Y+t*dy);
                        if(d<best-1e-9) { best=d;position=arc+t*len; }
                    }
                    arc+=len;
                }
                if(best>.45)return; // Pose lệch tuyến: giữ tiến độ cũ, không đoán nhánh.
                cursor=Math.Max(cursor,position);
                limit=first ? cursor+.3 : allowed;
                lastX=x;lastY=y;
            }
            internal PathPoint[] Remaining(PathPoint[] points)
            {
                double left=cursor;
                for(int i=1;i<points.Length;i++)
                {
                    var a=points[i-1];var b=points[i];double len=Distance(a.X,a.Y,b.X,b.Y);
                    if(len>1e-9 && left<len-1e-8)
                    {
                        double t=left/len;
                        return new[]{new PathPoint{X=a.X+t*(b.X-a.X),Y=a.Y+t*(b.Y-a.Y)}}.Concat(points.Skip(i)).ToArray();
                    }
                    left=Math.Max(0,left-len);
                }
                return points.Length==0 ? points : new[]{points[points.Length-1]};
            }
            private static double Distance(double x,double y,double a,double b)
            {return Math.Sqrt((x-a)*(x-a)+(y-b)*(y-b));}
        }
        private sealed class RobotLayer
        {
            internal readonly PathProgress Progress = new PathProgress();
            internal readonly List<PointF?> Trail = new List<PointF?>();
            internal double? X, Y, Yaw;
            internal bool Fresh, TargetFresh, PathFresh;
            internal string PathDisplayState = "unconfirmed";
            internal string BridgeId;
            internal MapPose Target;
            internal PathPoint[] Path = new PathPoint[0];
        }
        // Mỗi robot có một lớp vẽ riêng; dùng robot_id làm khóa để đường/vệt/đích không bị trộn.
        private readonly Dictionary<string, RobotLayer> robotLayers = new Dictionary<string, RobotLayer>();
        private readonly Dictionary<string, TrafficSnapshot> trafficLayers = new Dictionary<string, TrafficSnapshot>();
        public int TrafficZoneCount
        { get { var traffic = DisplayTraffic(); return traffic == null ? 0 : traffic.Zones.Length; } }
        // Sao chép snapshot rồi yêu cầu vẽ lại; Invalidate không gửi dữ liệu hay lệnh sang ROS.
        public void SetRobotTraffic(string id, TrafficSnapshot traffic)
        {
            TrafficSnapshot current;
            // Revision của gateway bao gồm trạng thái sở hữu. Map không cần sao chép 120 hình chữ nhật
            // mỗi tick UI khi dữ liệu và cờ fresh không đổi; tuổi/thời gian chờ vẫn hiển thị ở bảng.
            if (traffic != null && traffic.GeometryId != null && traffic.Revision != null && trafficLayers.TryGetValue(id, out current) &&
                current.GeometryId == traffic.GeometryId && current.Revision == traffic.Revision && current.IsFresh == traffic.IsFresh &&
                current.Available == traffic.Available && current.Enabled == traffic.Enabled) return;
            if (traffic == null) { if (!trafficLayers.Remove(id)) return; }
            else trafficLayers[id] = ControlWire.Copy(traffic);
            Invalidate();
        }
        // Ưu tiên thông tin giao thông còn mới của robot đang chọn; nếu thiếu, dùng kênh mới khác.
        // Các vùng do cùng gateway quản lý, nhưng dữ liệu UI có thể được lấy ở các thời điểm khác nhau.
        private TrafficSnapshot DisplayTraffic()
        {
            TrafficSnapshot selected;
            trafficLayers.TryGetValue(RobotId, out selected);
            if (selected != null && selected.Available && selected.Enabled && selected.IsFresh) return selected;
            var fresh = trafficLayers.Values.FirstOrDefault(t => t.Available && t.Enabled && t.IsFresh);
            return fresh ?? (selected != null && selected.Available && selected.Enabled ? selected :
                trafficLayers.Values.FirstOrDefault(t => t.Available && t.Enabled));
        }
        private string selectedRobotId = "robot_1";
        private RobotLayer Layer(string id)
        {
            RobotLayer layer;
            if (!robotLayers.TryGetValue(id, out layer)) { layer = new RobotLayer(); robotLayers.Add(id, layer); }
            return layer;
        }
        private List<PointF?> trail { get { return Layer(RobotId).Trail; } }
        // centerX/Y là tâm camera trong mét ROS; scale là số pixel màn hình trên một mét.
        private double centerX, centerY, scale = 80;
        private double? robotX { get { return Layer(RobotId).X; } set { Layer(RobotId).X = value; } }
        private double? robotY { get { return Layer(RobotId).Y; } set { Layer(RobotId).Y = value; } }
        private double? robotYaw { get { return Layer(RobotId).Yaw; } set { Layer(RobotId).Yaw = value; } }
        private bool poseFresh { get { return Layer(RobotId).Fresh; } set { Layer(RobotId).Fresh = value; } }
        private bool dragging, fit = true, followRobot, showTrail = true;
        private Point dragStart;
        private double dragCenterX, dragCenterY;
        private string bridgeId { get { return Layer(RobotId).BridgeId; } set { Layer(RobotId).BridgeId = value; } }
        private MapInteractionMode interactionMode;
        // draft là đích chưa gửi; activeTarget và plannedPath là thông tin điều hướng được ROS xác nhận.
        private MapPose draft;
        private MapPose activeTarget { get { return Layer(RobotId).Target; } set { Layer(RobotId).Target = value; } }
        private PathPoint[] plannedPath { get { return Layer(RobotId).Path; } set { Layer(RobotId).Path = value; } }
        private bool plannedPathFresh { get { return Layer(RobotId).PathFresh; } set { Layer(RobotId).PathFresh = value; } }
        private bool activeTargetFresh { get { return Layer(RobotId).TargetFresh; } set { Layer(RobotId).TargetFresh = value; } }
        private bool selectingPose, showPath = true;
        public string RobotId
        {
            get { return selectedRobotId; }
            set { if (String.IsNullOrEmpty(value)) return; selectedRobotId = value; Layer(value); if (followRobot) CenterRobot(); Invalidate(); }
        }
        public int FleetRobotCount { get { return robotLayers.Count; } }
        public int GetTrailPointCount(string id) { return Layer(id).Trail.Count; }
        public void SetRobotNavigation(string id, MapPose target, bool targetFresh, PathPoint[] path, bool pathFresh)
        { SetRobotNavigation(id, target, targetFresh, path, pathFresh ? "current" : "unconfirmed"); }
        public void SetRobotNavigation(string id, MapPose target, bool targetFresh, PathPoint[] path, string displayState)
        {
            displayState = displayState == "current" || displayState == "waiting" ? displayState : "unconfirmed";
            bool pathFresh = displayState == "current";
            var layer = Layer(id);
            // Snapshot có thể là bản sao mới nhưng hình học không đổi.
            // So giá trị để không yêu cầu vẽ lại cả nhà máy mỗi tick kiểm tra lease.
            if (SamePose(layer.Target, target) && layer.TargetFresh == targetFresh &&
                SamePath(layer.Path, path) && layer.PathFresh == pathFresh && layer.PathDisplayState == displayState) return;
            if(!SamePath(layer.Path,path) || !SamePose(layer.Target,target))layer.Progress.Reset();
            layer.Target = target; layer.TargetFresh = targetFresh;
            layer.Path = path ?? new PathPoint[0]; layer.PathFresh = pathFresh; layer.PathDisplayState = displayState;
            if(layer.Fresh && layer.X.HasValue && layer.Y.HasValue)layer.Progress.Advance(layer.Path,layer.X.Value,layer.Y.Value);
            Invalidate();
        }
        private static bool SamePose(MapPose a, MapPose b)
        {
            return ReferenceEquals(a, b) || a != null && b != null &&
                a.X == b.X && a.Y == b.Y && a.Yaw == b.Yaw && a.Label == b.Label;
        }
        private static bool SamePath(PathPoint[] a, PathPoint[] b)
        {
            if (ReferenceEquals(a, b)) return true;
            int count = a == null ? 0 : a.Length;
            if (count != (b == null ? 0 : b.Length)) return false;
            for (int i = 0; i < count; i++)
                if (a[i].X != b[i].X || a[i].Y != b[i].Y) return false;
            return true;
        }
        // Pose null/cũ giữ lớp hiển thị nhưng ngắt vệt; bước nhảy quá 1 m cũng tạo đoạn vệt mới.
        public void SetRobotPose(string id, double? x, double? y, double? yaw, bool fresh, string epoch, bool newSample)
        {
            var layer = Layer(id);
            bool valid = fresh && x.HasValue && y.HasValue && yaw.HasValue;
            bool changed = layer.BridgeId != epoch || layer.X != x || layer.Y != y ||
                layer.Yaw != yaw || layer.Fresh != valid;
            int previousTrailCount = layer.Trail.Count;
            if (layer.BridgeId != epoch || !fresh)
            { if (layer.Trail.Count > 0 && layer.Trail[layer.Trail.Count - 1].HasValue) layer.Trail.Add(null); }
            if(layer.BridgeId!=epoch)layer.Progress.Reset();
            layer.BridgeId = epoch; layer.X = x; layer.Y = y; layer.Yaw = yaw;
            layer.Fresh = valid;
            if(valid && newSample)layer.Progress.Advance(layer.Path,x.Value,y.Value);
            if (layer.Fresh && newSample)
            {
                var point = new PointF((float)x.Value, (float)y.Value);
                PointF? previous = layer.Trail.Count > 0 ? layer.Trail[layer.Trail.Count - 1] : null;
                double distance = previous.HasValue ? Math.Sqrt(Math.Pow(point.X - previous.Value.X, 2) + Math.Pow(point.Y - previous.Value.Y, 2)) : Double.PositiveInfinity;
                if (previous.HasValue && distance > 1) layer.Trail.Add(null);
                if (!previous.HasValue || distance >= .005) layer.Trail.Add(point);
            }
            while (layer.Trail.Count > 5000) layer.Trail.RemoveAt(0);
            changed |= previousTrailCount != layer.Trail.Count;
            if (!changed) return;
            if (id == RobotId && followRobot && layer.Fresh) CenterRobot();
            Invalidate();
        }
        public static Color RobotColor(string id)
        {
            if (id == "robot_1") return Color.FromArgb(0, 104, 190);
            if (id == "robot_2") return Color.FromArgb(193, 83, 0);
            if (id == "robot_4") return Color.FromArgb(20, 145, 70);
            if (id == "robot_5") return Color.FromArgb(215, 55, 115);
            return Color.FromArgb(124, 65, 174);
        }
        public bool ShowPath { get { return showPath; } set { showPath = value; Invalidate(); } }
        public MapInteractionMode InteractionMode
        {
            get { return interactionMode; }
            set { interactionMode = value; if (value != MapInteractionMode.Pan) followRobot = false; Cursor = value == MapInteractionMode.Pan ? Cursors.Hand : Cursors.Cross; Invalidate(); }
        }
        private bool? draftValid;
        public bool? PreviewValid { get { return draftValid; } }
        // null: chưa xác minh; false: đích bị chặn. Màu không tự thay đổi tọa độ người vận hành chọn.
        public void SetPreviewValidation(bool? valid) { if (draftValid != valid) { draftValid = valid; Invalidate(); } }
        public event EventHandler<PosePreviewEventArgs> PosePreviewChanged;
        public event EventHandler ClearPreviewRequested;
        // Bỏ nháp phải hủy cả thao tác kéo/chọn và mouse capture để sự kiện chuột sau đó
        // không tiếp tục sửa đối tượng draft đã bị xóa.
        public void SetPreview(MapPose pose)
        {
            if (pose == null) { selectingPose = false; dragging = false; Capture = false; }
            draft = pose; draftValid = null; Invalidate();
        }
        // Tuổi đích và tuổi path truyền riêng để vẽ dữ liệu cũ bằng kiểu/màu phù hợp.
        public void SetNavigation(MapPose target, bool targetFresh, PathPoint[] path, bool pathFresh)
        { SetRobotNavigation(RobotId, target, targetFresh, path, pathFresh); }
        public void SetNavigation(MapPose target, bool targetFresh, PathPoint[] path, string displayState)
        { SetRobotNavigation(RobotId, target, targetFresh, path, displayState); }
        // Đổi vị trí chuột từ pixel về mét map: trừ tâm màn hình, chia scale và đảo dấu Y.
        public PointF ScreenToWorld(Point point)
        { return new PointF((float)(centerX + (point.X - Width / 2.0) / scale), (float)(centerY - (point.Y - Height / 2.0) / scale)); }

        public int TrailPointCount { get { return trail.Count; } }
        public bool FollowRobot { get { return followRobot; } set { followRobot = value; if (value) CenterRobot(); Invalidate(); } }
        public bool ShowTrail { get { return showTrail; } set { showTrail = value; Invalidate(); } }
        // Nạp mặt bằng vector và kiểm tra nó khớp occupancy map trước khi công bố map mới.
        // Nếu nạp lỗi, bỏ cả map/layout để không vẽ hình học kho cũ lên một bản đồ khác.
        public WarehouseMap Map
        {
            get { return map; }
            set
            {
                // Load and validate before publishing a map: never draw stale geometry over a different occupancy map.
                WarehouseLayout candidate;
                try { candidate = value == null ? null : WarehouseLayout.LoadForMap(value); }
                catch { map = null; layout = null; SetWarehouseInventory(null, false); SetPreview(null); Invalidate(); throw; }
                map = value; layout = candidate; SetFactoryInventory(null, false); SetWarehouseInventory(null, false); hoverText = null; mapTooltip.SetToolTip(this, null); FitMap();
            }
        }
        // Đổi mặt bằng phải bỏ vệt, path và traffic của bộ hình học trước.
        public void ResetLayoutLayers()
        {
            robotLayers.Clear(); trafficLayers.Clear(); draft = null; draftValid = null;
            SetFactoryInventory(null, false); SetWarehouseInventory(null, false);
            // Hai loại mặt bằng dùng chung cache tải hàng; bỏ cả dữ liệu dù khóa cache đã là null.
            warehouseMasks = warehouseCargo = null; warehouseCargoRobotIds = warehouseCargoKinds = null;
            warehouseInventoryKey = null; warehouseInventoryFresh = false;
            hoverText = null; mapTooltip.SetToolTip(this, null); Invalidate();
        }
        public string EmptyMessage { get; set; }
        public event EventHandler ManualPan;

        // Double buffering giảm nhấp nháy khi robot/path cập nhật; ResizeRedraw vẽ lại khi đổi kích thước.
        public WarehouseMapControl()
        {
            SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw | ControlStyles.UserPaint, true);
            BackColor = Color.FromArgb(231, 237, 243); Cursor = Cursors.Cross; TabStop = true;
            EmptyMessage = "Đang nạp bản đồ kho..."; RobotId = "robot_1";
        }
        // Đổi bốn góc ảnh map sang tọa độ thế giới để tìm khung bao, rồi chọn tâm và scale vừa control.
        // Phép tính dùng transform của map nên vẫn đúng khi origin có góc xoay.
        public void FitMap()
        {
            fit = true;
            if (map != null && ClientSize.Width > 0 && ClientSize.Height > 0)
            {
                var corners = new[] { map.PixelToWorld(0, 0), map.PixelToWorld(map.Width, 0), map.PixelToWorld(0, map.Height), map.PixelToWorld(map.Width, map.Height) };
                double xmin = corners[0].X, xmax = xmin, ymin = corners[0].Y, ymax = ymin;
                foreach (PointF p in corners) { xmin = Math.Min(xmin, p.X); xmax = Math.Max(xmax, p.X); ymin = Math.Min(ymin, p.Y); ymax = Math.Max(ymax, p.Y); }
                centerX = (xmin + xmax) * 0.5; centerY = (ymin + ymax) * 0.5;
                scale = Math.Max(0.01, Math.Min((ClientSize.Width - 56) / (xmax - xmin), (ClientSize.Height - 56) / (ymax - ymin)));
            }
            if (followRobot) CenterRobot();
            Invalidate();
        }
        // Xóa vệt chỉ xóa dữ liệu vẽ cục bộ; robot và action ROS vẫn giữ trạng thái hiện tại.
        public void ClearTrail() { trail.Clear(); Invalidate(); }
        // Thêm ngắt đoạn, không xóa vệt trước đó; giới hạn 5.000 điểm tránh tăng bộ nhớ vô hạn.
        public void BreakTrail()
        {
            if (trail.Count > 0 && trail[trail.Count - 1].HasValue) trail.Add(null);
            while (trail.Count > 5000) trail.RemoveAt(0);
        }
        // epoch là bridge_id: đổi phiên bridge hoặc pose mất độ mới sẽ ngắt vệt hành trình.
        // Chỉ newSample bổ sung điểm; timer vẽ lại cùng telemetry không làm dài vệt giả.
        public void SetPose(double? x, double? y, double? yaw, bool fresh, string epoch, bool newSample)
        {
            SetRobotPose(RobotId, x, y, yaw, fresh, epoch, newSample);
        }
        // Chế độ bám đặt tâm camera vào robot và tắt fit tự động; không thay đổi tọa độ robot ROS.
        private void CenterRobot()
        {
            if (robotX.HasValue && robotY.HasValue) { centerX = robotX.Value; centerY = robotY.Value; fit = false; }
        }
        // Phép đổi ngược ScreenToWorld: dịch theo tâm camera, nhân scale và đảo dấu trục Y.
        public PointF WorldToScreen(double x, double y) { return new PointF((float)(Width / 2.0 + (x - centerX) * scale), (float)(Height / 2.0 - (y - centerY) * scale)); }
        private PointF Screen(double x, double y) { return WorldToScreen(x, y); }
        // Chỉ tự vừa khung khi fit còn bật; giữ góc nhìn người vận hành sau pan/zoom thủ công.
        protected override void OnResize(EventArgs e) { base.OnResize(e); if (fit) FitMap(); }
        // Zoom theo hệ số 1,2 mỗi nấc, giữ điểm thế giới dưới con trỏ đứng yên trên màn hình.
        // Khi bám robot, camera vẫn dùng tâm robot thay vì neo tại chuột.
        protected override void OnMouseWheel(MouseEventArgs e)
        {
            base.OnMouseWheel(e);
            double x = centerX + (e.X - Width / 2.0) / scale, y = centerY - (e.Y - Height / 2.0) / scale;
            scale = Math.Max(1, Math.Min(2000, scale * Math.Pow(1.2, e.Delta / 120.0))); fit = false;
            if (!followRobot) { centerX = x - (e.X - Width / 2.0) / scale; centerY = y + (e.Y - Height / 2.0) / scale; }
            Invalidate();
        }
        // Ở chế độ chọn pose, điểm nhấn là X/Y nháp; ở Pan, lưu tâm camera và điểm kéo ban đầu.
        // Mouse capture giữ chuỗi thao tác ngay cả khi con trỏ đi ra ngoài control.
        protected override void OnMouseDown(MouseEventArgs e)
        {
            base.OnMouseDown(e); Focus();
            if (e.Button != MouseButtons.Left || map == null) return;
            if (interactionMode != MapInteractionMode.Pan)
            {
                followRobot = false; selectingPose = true; Capture = true; dragStart = e.Location;
                PointF world = ScreenToWorld(e.Location);
                draft = new MapPose { X = world.X, Y = world.Y, Yaw = draft == null ? 0 : draft.Yaw };
                PublishPreview(); return;
            }
            dragging = true; Capture = true; dragStart = e.Location; dragCenterX = centerX; dragCenterY = centerY; fit = false; followRobot = false;
            if (ManualPan != null) ManualPan(this, EventArgs.Empty);
            Cursor = Cursors.SizeAll;
        }
        // Kéo sau khi chọn pose đặt yaw bằng atan2 của vector trong hệ map, đơn vị radian.
        // Ngưỡng vài pixel tránh đổi hướng khi chỉ nhấn; Pan chỉ đổi tâm camera.
        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e);
            if (!selectingPose && !dragging) UpdateHover(e.Location);
            if (selectingPose)
            {
                PointF world = ScreenToWorld(e.Location);
                if (Math.Abs(e.X - dragStart.X) + Math.Abs(e.Y - dragStart.Y) > 3)
                    draft.Yaw = Math.Atan2(world.Y - draft.Y, world.X - draft.X);
                PublishPreview(); return;
            }
            if (!dragging) return;
            centerX = dragCenterX - (e.X - dragStart.X) / scale; centerY = dragCenterY + (e.Y - dragStart.Y) / scale; Invalidate();
        }
        // Nhả chuột kết thúc chọn/kéo và trả capture; nháp vẫn còn để xem trước, chưa được gửi.
        protected override void OnMouseUp(MouseEventArgs e)
        { base.OnMouseUp(e); dragging = false; selectingPose = false; Capture = false; Cursor = interactionMode == MapInteractionMode.Pan ? Cursors.Hand : Cursors.Cross; }
        // Mất capture cũng kết thúc gesture, tránh kéo tiếp khi cửa sổ/control khác nhận chuột.
        protected override void OnMouseCaptureChanged(EventArgs e)
        { base.OnMouseCaptureChanged(e); if (!Capture) { selectingPose = false; dragging = false; } }
        // Phát bản sao X/Y/yaw để form không giữ cùng đối tượng đang bị control sửa khi kéo chuột.
        private void PublishPreview()
        {
            Invalidate(); var handler = PosePreviewChanged;
            if (handler != null) handler(this, new PosePreviewEventArgs(new MapPose { X = draft.X, Y = draft.Y, Yaw = draft.Yaw }));
        }
        // Cho control nhận Escape để bỏ nháp ngay trong thao tác chọn pose.
        protected override bool IsInputKey(Keys keyData) { return keyData == Keys.Escape || base.IsInputKey(keyData); }
        // Escape hủy gesture rồi nhờ form xóa nháp; thao tác này không gửi cancel cho action Nav2.
        protected override void OnKeyDown(KeyEventArgs e)
        {
            base.OnKeyDown(e);
            if (e.KeyCode != Keys.Escape) return;
            selectingPose = false; Capture = false;
            if (ClearPreviewRequested != null) ClearPreviewRequested(this, EventArgs.Empty);
            e.Handled = true;
        }
        // Thứ tự lớp vẽ: mặt bằng, path Nav2, vệt đã đi, đích thật, nháp và cuối cùng robot.
        // Pose/path cũ vẫn nhìn thấy với màu xám hoặc nét đứt để người vận hành biết dữ liệu đã quá hạn.
        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e); var g = e.Graphics;
            cargoIconScale = g.DpiX / 96f; // Giữ biểu tượng dễ đọc trên màn hình có DPI khác nhau.
            if (map == null) { TextRenderer.DrawText(g, EmptyMessage, Font, ClientRectangle, Color.DimGray, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.WordBreak); return; }
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.PixelOffsetMode = PixelOffsetMode.HighQuality;
            DrawFloorplan(g);
            DrawWarehouseInventory(g);
            DrawFactoryInventory(g);
            DrawTraffic(g);
            foreach (var entry in robotLayers) if (entry.Key != RobotId) DrawRobotLayer(g, entry.Key, entry.Value, false);
            DrawRobotLayer(g, RobotId, Layer(RobotId), true);
            if (draft != null) DrawTarget(g, draft, draftValid == false ? Color.Firebrick : Color.FromArgb(210, 110, 12), interactionMode == MapInteractionMode.InitialPose ? "Pose nháp " + RobotMapLabel(RobotId) : "Đích nháp " + RobotMapLabel(RobotId), true);
            // World axes: +X right, +Y up, independent of map origin orientation.
            int left = 20, bottom = Height - 26;
            using (var pen = new Pen(Color.FromArgb(66, 84, 101), 2))
            {
                pen.EndCap = LineCap.ArrowAnchor; g.DrawLine(pen, left, bottom, left + 42, bottom); g.DrawLine(pen, left, bottom, left, bottom - 42);
            }
            TextRenderer.DrawText(g, "+X", Font, new Point(left + 47, bottom - 10), Color.FromArgb(66, 84, 101));
            TextRenderer.DrawText(g, "+Y", Font, new Point(left - 6, bottom - 64), Color.FromArgb(66, 84, 101));
            // Thước mét dùng cùng scale với map nên vẫn đúng sau pan/zoom.
            double rulerMeters = scale >= 100 ? 0.5 : 1;
            float ruler = (float)(rulerMeters * scale), right = Width - 24, rulerBottom = Height - 7;
            using (var pen = new Pen(Color.FromArgb(66, 84, 101), 2)) g.DrawLine(pen, right - ruler, rulerBottom, right, rulerBottom);
            TextRenderer.DrawText(g, rulerMeters.ToString("0.#", System.Globalization.CultureInfo.InvariantCulture) + " m", Font, new Point((int)(right - ruler), Height - 25), Color.FromArgb(66, 84, 101), BackColor);
        }
        // Dải quyền là hợp các đĩa tròn quét dọc đường tâm, đúng bán kính tính bằng mét.
        // Chỉ đổi mét sang pixel ở đây; không nội suy từ lưới và không lấy cả đường Nav2.
        private Region CorridorRegion(TrafficSnapshot traffic)
        {
            var result = new Region(); result.MakeEmpty();
            var points = traffic.Corridor ?? new PathPoint[0];
            float radius = (float)(traffic.CorridorRadius * scale);
            if (radius <= 0 || points.Length == 0) return result;
            for (int i = 0; i < points.Length; i++)
            {
                var p = Screen(points[i].X, points[i].Y);
                using (var disk = new GraphicsPath())
                { disk.AddEllipse(p.X-radius, p.Y-radius, 2*radius, 2*radius); result.Union(disk); }
                if (i == 0) continue;
                var a = Screen(points[i-1].X, points[i-1].Y);
                double dx = p.X-a.X, dy = p.Y-a.Y, length = Math.Sqrt(dx*dx+dy*dy);
                if (length < .0001) continue;
                float nx = (float)(-dy/length*radius), ny = (float)(dx/length*radius);
                using (var strip = new GraphicsPath())
                {
                    strip.AddPolygon(new[] { new PointF(a.X+nx,a.Y+ny), new PointF(p.X+nx,p.Y+ny),
                        new PointF(p.X-nx,p.Y-ny), new PointF(a.X-nx,a.Y-ny) });
                    result.Union(strip);
                }
            }
            return result;
        }
        public int TrafficCorridorCount
        { get { return trafficLayers.Values.Count(t => t.Available && t.Enabled && t.HasCorridor && t.Corridor != null && t.Corridor.Length > 0); } }
        private void DrawTraffic(Graphics g)
        {
            foreach (var entry in trafficLayers.OrderBy(e => e.Key))
            {
                var traffic = entry.Value;
                if (!traffic.Available || !traffic.Enabled || !traffic.HasCorridor ||
                    traffic.Corridor == null || traffic.Corridor.Length == 0) continue;
                Color color = traffic.IsFresh ? RobotColor(entry.Key) : Color.Gray;
                using (var region = CorridorRegion(traffic))
                using (var fill = new SolidBrush(Color.FromArgb(traffic.IsFresh ? 48 : 15, color)))
                    g.FillRegion(fill, region);
                // Đường tâm mảnh giúp nhận ra dữ liệu cũ mà không vẽ lại các ô lưới.
                if (!traffic.IsFresh && traffic.Corridor.Length > 1)
                    using (var pen = new Pen(Color.FromArgb(110, Color.Gray), 1f))
                    { pen.DashStyle = DashStyle.Dot; g.DrawLines(pen, traffic.Corridor.Select(p => Screen(p.X,p.Y)).ToArray()); }
            }
        }
        // Vẽ từng robot theo dữ liệu của chính nó; robot đang chọn có viền đậm để dễ nhận biết.
        private void DrawRobotLayer(Graphics g, string id, RobotLayer layer, bool selected)
        {
            var plannedPath = layer.Progress.Remaining(layer.Path); bool plannedPathFresh = layer.PathFresh;
            var trail = layer.Trail; var activeTarget = layer.Target; bool activeTargetFresh = layer.TargetFresh;
            var robotX = layer.X; var robotY = layer.Y; var robotYaw = layer.Yaw; bool poseFresh = layer.Fresh;
            if (showPath && plannedPath.Length > 1)
            {
                // Đường chờ giữ màu robot nhưng nhạt/nét đứt; chỉ mất xác nhận mới tô xám.
                bool waiting = layer.PathDisplayState == "waiting";
                Color pathColor = plannedPathFresh ? Color.FromArgb(120, 66, 190) :
                    waiting ? Color.FromArgb(115, RobotColor(id)) : Color.FromArgb(145, 135, 145);
                using (var pen = new Pen(pathColor, 3))
                {
                    pen.DashStyle = plannedPathFresh ? DashStyle.Solid : DashStyle.Dash;
                    for (int index = 1; index < plannedPath.Length; index++)
                        g.DrawLine(pen, Screen(plannedPath[index - 1].X, plannedPath[index - 1].Y), Screen(plannedPath[index].X, plannedPath[index].Y));
                }
            }
            // Duyệt vệt có điểm null: null reset điểm trước nên hai đoạn tách biệt không được nối với nhau.
            if (showTrail)
            {
                using (var pen = new Pen(Color.FromArgb(130, RobotColor(id)), 2))
                {
                    PointF? previous = null;
                    foreach (PointF? p in trail)
                    {
                        if (p.HasValue && previous.HasValue) g.DrawLine(pen, Screen(previous.Value.X, previous.Value.Y), Screen(p.Value.X, p.Value.Y));
                        previous = p;
                    }
                }
            }
            if (activeTarget != null) DrawTarget(g, activeTarget, activeTargetFresh ? Color.FromArgb(27, 127, 71) : Color.Gray,
                "Đích " + RobotMapLabel(id), false);
            // Robot có vị trí và yaw thì được vẽ; mũi tên dùng cos/sin và đảo Y màn hình.
            // Bán kính tối thiểu giữ robot dễ nhìn khi thu nhỏ, không biểu diễn chính xác khoảng hở an toàn Nav2.
            if (robotX.HasValue && robotY.HasValue && robotYaw.HasValue)
            {
                PointF position = Screen(robotX.Value, robotY.Value);
                float radius = (float)Math.Max(7, 0.14 * scale);
                Color color = RobotBodyColor(id, poseFresh);
                using (var brush = new SolidBrush(Color.FromArgb(180, color))) g.FillEllipse(brush, position.X - radius, position.Y - radius, radius * 2, radius * 2);
                using (var pen = new Pen(selected ? Color.FromArgb(25, 40, 55) : Color.White, selected ? 3 : 2)) g.DrawEllipse(pen, position.X - radius, position.Y - radius, radius * 2, radius * 2);
                double yaw = robotYaw.Value;
                float length = radius + 13;
                var tip = new PointF(position.X + (float)Math.Cos(yaw) * length, position.Y - (float)Math.Sin(yaw) * length);
                using (var pen = new Pen(color, 3)) { pen.EndCap = LineCap.ArrowAnchor; g.DrawLine(pen, position, tip); }
                DrawRobotCargo(g, id, position, radius, yaw);
                string label = RobotMapLabel(id);
                TextRenderer.DrawText(g, label, Font, new Point((int)position.X + 12, (int)position.Y + 12), color, Color.FromArgb(230, 237, 243));
            }
        }
        // Vẽ hình học vector đã đối chiếu với bản đồ mô phỏng: nền, khu vực, vật cản và trạm sạc.
        // Vẽ khu vực trước kệ/tường để màu nền không che vật cản.
        private void DrawFloorplan(Graphics graphics)
        {
            RectangleF bounds = layout.Bounds;
            PointF topLeft = Screen(bounds.Left, bounds.Bottom), bottomRight = Screen(bounds.Right, bounds.Top);
            var floor = RectangleF.FromLTRB(topLeft.X, topLeft.Y, bottomRight.X, bottomRight.Y);
            using (var shadow = new SolidBrush(Color.FromArgb(28, 55, 70, 85))) graphics.FillRectangle(shadow, floor.X + 5, floor.Y + 6, floor.Width, floor.Height);
            using (var brush = new SolidBrush(Color.FromArgb(249, 251, 253))) graphics.FillRectangle(brush, floor);
            DrawFactoryServiceAreas(graphics);
            // Ghép sàn đường trước khi vẽ để không còn đường viền cắt ngang ở chỗ nối.
            if(FactoryPresentation)DrawFactoryRoads(graphics);
            foreach (var feature in layout.Features)
                if (feature.Role == "zone" && !(FactoryPresentation && feature.Id.StartsWith("factory_road_"))) DrawZone(graphics, feature);
            foreach (var feature in layout.Features)
                if (feature.Role != "zone") DrawFixture(graphics, feature);
            DrawChargingBays(graphics);
        }
        private void DrawFactoryRoads(Graphics graphics)
        {
            var polygons=layout.Features.Where(f=>f.Role=="zone" && f.Id.StartsWith("factory_road_")).Select(FeatureScreenPoints).ToArray();
            using(var road=new Region())
            {
                road.MakeEmpty();
                foreach(var polygon in polygons)
                    using(var path=new GraphicsPath()){path.AddPolygon(polygon);road.Union(path);}
                using(var fill=new SolidBrush(Color.FromArgb(219,227,234)))graphics.FillRegion(fill,road);
                var saved=graphics.Save();
                try
                {
                    // Chỉ nửa nét ngoài hợp vùng được vẽ: biên nằm trong đường khác bị cắt bỏ.
                    graphics.ExcludeClip(road);
                    using(var edge=new Pen(Color.FromArgb(176,190,200),2f))
                        foreach(var polygon in polygons)graphics.DrawPolygon(edge,polygon);
                }
                finally{graphics.Restore(saved);}
            }
        }
        // Góc feature đã nằm trong hệ map; đổi từng góc sang pixel trước khi vẽ đa giác.
        private PointF[] FeatureScreenPoints(WarehouseFeature feature)
        {
            PointF[] corners = feature.Corners();
            for (int index = 0; index < corners.Length; index++) corners[index] = Screen(corners[index].X, corners[index].Y);
            return corners;
        }
        // Đổi điểm cục bộ của feature bằng xoay yaw rồi tịnh tiến X/Y, sau đó đổi sang màn hình.
        // Các chi tiết trang trí kệ/vạch vẫn bám hình học khi feature có góc xoay.
        private PointF FeaturePoint(WarehouseFeature feature, double x, double y)
        {
            double c = Math.Cos(feature.Yaw), s = Math.Sin(feature.Yaw);
            return Screen(feature.X + c * x - s * y, feature.Y + s * x + c * y);
        }
        // Mỗi vùng chức năng có màu/nhãn riêng; vạch người đi bộ nằm trong footprint thật của vùng.
        private void DrawZone(Graphics graphics, WarehouseFeature feature)
        {
            Color fill, edge;
            if(feature.Id.StartsWith("factory_road_")) {fill=Color.FromArgb(219,227,234);edge=Color.FromArgb(176,190,200);}
            else if(feature.Id.StartsWith("IN_")) {fill=Color.FromArgb(250,228,139);edge=Color.DarkGoldenrod;}
            else if(feature.Id.StartsWith("OUT_")) {fill=Color.FromArgb(169,218,242);edge=Color.SteelBlue;}
            else if(feature.Id.StartsWith("Q")) {fill=Color.FromArgb(225,211,242);edge=Color.MediumPurple;}
            else if(feature.Id.StartsWith("S")) {fill=Color.FromArgb(231,244,234);edge=Color.FromArgb(173,204,181);}
            else switch (feature.Id)
            {
                case "zone_nhan_hang": fill = Color.FromArgb(216, 235, 252); edge = Color.FromArgb(99, 156, 205); break;
                case "zone_xuat_hang": fill = Color.FromArgb(252, 228, 205); edge = Color.FromArgb(202, 142, 86); break;
                case "zone_tram_sac": fill = Color.FromArgb(216, 239, 222); edge = Color.FromArgb(93, 153, 109); break;
                case "zone_dong_goi": fill = Color.FromArgb(235, 224, 246); edge = Color.FromArgb(158, 121, 190); break;
                default: fill = Color.FromArgb(251, 242, 192); edge = Color.FromArgb(194, 165, 74); break;
            }
            PointF[] points = FeatureScreenPoints(feature);
            using (var brush = new SolidBrush(fill)) graphics.FillPolygon(brush, points);
            using (var pen = new Pen(edge, 1.3f)) { if (feature.Id == "zone_loi_cat_ngang") pen.DashStyle = DashStyle.Dash; graphics.DrawPolygon(pen, points); }
            if (feature.Id == "zone_loi_di_bo")
            {
                // Edge markings remain inside the exact pedestrian zone footprint.
                using (var pen = new Pen(Color.FromArgb(200, 174, 62), 1.5f))
                    for (double x = -feature.Width / 2 + .04; x < feature.Width / 2 - .10; x += .22)
                    {
                        graphics.DrawLine(pen, FeaturePoint(feature, x, -feature.Height / 2 + .025), FeaturePoint(feature, x + .08, -feature.Height / 2 + .10));
                        graphics.DrawLine(pen, FeaturePoint(feature, x, feature.Height / 2 - .10), FeaturePoint(feature, x + .08, feature.Height / 2 - .025));
                    }
            }
            if (feature.Id == "zone_tram_sac") return; // Header and each physical bay are labelled together below.
            // Giữ hình học/màu và ID để chọn đích; chỉ ẩn chữ trên các ô IN/OUT/Q.
            if (FactoryPresentation && (feature.Id.StartsWith("IN_") || feature.Id.StartsWith("OUT_") || feature.Id.StartsWith("Q"))) return;
            string label = feature.Label;
            if (feature.Id == "zone_nhan_hang") label = "NHẬN\nHÀNG";
            else if (feature.Id == "zone_xuat_hang") label = "XUẤT\nHÀNG";
            else if (feature.Id == "zone_dong_goi") label = "ĐÓNG\nGÓI";
            if(feature.Id.StartsWith("IN_") || feature.Id.StartsWith("OUT_") || feature.Id.StartsWith("Q") || feature.Id.StartsWith("S"))
            {
                Color textColor=feature.Id.StartsWith("S") ? Color.FromArgb(75,120,88) : edge;
                DrawCenteredLabel(graphics,label,Screen(feature.X,feature.Y),textColor,fill,Math.Max(36,(float)(feature.Width*scale-4)),16,6.5f);
                return;
            }
            DrawCenteredLabel(graphics, label, Screen(feature.X, feature.Y), edge, fill,
                (float)(feature.Width * scale - 8), (float)(feature.Height * scale - 8), feature.Id == "zone_loi_cat_ngang" ? 8.5f : 9.5f);
        }
        // Tường, kệ, vách và cột được vẽ theo hình dạng/kích thước từ layout, giữ tọa độ ROS.
        // Cột tròn dùng bán kính mét; kệ chữ nhật dùng các góc đã xoay của feature.
        private void DrawFixture(Graphics graphics, WarehouseFeature feature)
        {
            Color fill, edge;
            if (feature.Role == "wall") { fill = Color.FromArgb(59, 75, 91); edge = Color.FromArgb(38, 52, 66); }
            else if (feature.Role == "shelf") { fill = Color.FromArgb(205, 170, 126); edge = Color.FromArgb(119, 83, 48); }
            else if(feature.Role == "machine") {fill=Color.FromArgb(200,218,232);edge=Color.FromArgb(79,113,139);}
            else if(feature.Role == "buffer") {fill=Color.FromArgb(220,213,190);edge=Color.FromArgb(125,117,95);}
            else if (feature.Role == "divider") { fill = Color.FromArgb(211, 157, 65); edge = Color.FromArgb(150, 103, 35); }
            else { fill = Color.FromArgb(88, 151, 169); edge = Color.FromArgb(48, 101, 118); }
            if (feature.Shape == "circle")
            {
                var p = Screen(feature.X, feature.Y); float diameter = (float)(2 * feature.Radius * scale);
                var rectangle = new RectangleF(p.X - diameter / 2, p.Y - diameter / 2, diameter, diameter);
                using (var brush = new SolidBrush(fill)) graphics.FillEllipse(brush, rectangle);
                using (var pen = new Pen(edge, 1.5f)) graphics.DrawEllipse(pen, rectangle);
                DrawCenteredLabel(graphics, "CỘT", p, Color.White, fill, diameter - 6, diameter - 6, 8);
                return;
            }
            PointF[] points = FeatureScreenPoints(feature);
            if (feature.Role == "shelf")
            {
                var shadow = (PointF[])points.Clone();
                for (int index = 0; index < shadow.Length; index++) { shadow[index].X += 2; shadow[index].Y += 3; }
                using (var brush = new SolidBrush(Color.FromArgb(30, 66, 47, 31))) graphics.FillPolygon(brush, shadow);
            }
            using (var brush = new SolidBrush(fill)) graphics.FillPolygon(brush, points);
            using (var pen = new Pen(edge, feature.Role == "wall" ? 1.2f : 1.5f)) graphics.DrawPolygon(pen, points);
            if(feature.Role == "machine")
            {
                using(var machinePen=new Pen(Color.FromArgb(110,140,160),1.5f))
                    for(int i=0;i<2;i++)
                    {var a=FeaturePoint(feature,-feature.Width*.4+i*feature.Width*.48,-feature.Height*.13);var b=FeaturePoint(feature,-feature.Width*.1+i*feature.Width*.48,feature.Height*.30);graphics.DrawRectangle(machinePen,Math.Min(a.X,b.X),Math.Min(a.Y,b.Y),Math.Abs(b.X-a.X),Math.Abs(b.Y-a.Y));}
                DrawFactoryMachineTitle(graphics,feature,fill);
            }
            if (feature.Role == "shelf")
            {
                using (var divider = new Pen(Color.FromArgb(162, 124, 82), 1))
                {
                    int bays = Math.Max(2, (int)Math.Round(feature.Height / .25));
                    for (int index = 1; index < bays; index++)
                    {
                        double y = -feature.Height / 2 + feature.Height * index / bays;
                        graphics.DrawLine(divider, FeaturePoint(feature, -feature.Width / 2 + .025, y), FeaturePoint(feature, feature.Width / 2 - .025, y));
                    }
                    graphics.DrawLine(divider, FeaturePoint(feature, -feature.Width / 2 + .04, -feature.Height / 2 + .025), FeaturePoint(feature, -feature.Width / 2 + .04, feature.Height / 2 - .025));
                }
                DrawCenteredLabel(graphics, feature.Label, Screen(feature.X, feature.Y), Color.FromArgb(92, 59, 28), Color.FromArgb(242, 229, 207),
                    (float)(feature.Width * scale - 8), (float)(feature.Height * scale - 8), 10);
            }
            else if (feature.Id == "landmark_east_cabinet")
                DrawCenteredLabel(graphics, "TỦ\nKỸ THUẬT", Screen(feature.X, feature.Y), Color.White, fill, (float)(feature.Width * scale - 6), (float)(feature.Height * scale - 6), 8);
        }
        // Chia nhãn ba ô sạc theo vị trí hai vách vật lý trong layout để nhãn khớp mặt bằng mô phỏng.
        private void DrawChargingBays(Graphics graphics)
        {
            var zone = layout.Find("zone_tram_sac");
            if (zone == null) return;
            Color text = Color.FromArgb(55, 115, 72), background = Color.FromArgb(216, 239, 222);
            DrawCenteredLabel(graphics, zone.Label, Screen(zone.X, zone.Y + zone.Height * .34), text, background,
                (float)(zone.Width * scale - 6), (float)(zone.Height * scale * .28), 9.5f);
            var first = layout.Find("fence_tram_sac_1"); var second = layout.Find("fence_tram_sac_2");
            if (first == null || second == null) return;
            double[] boundaries = { zone.X - zone.Width / 2, first.X, second.X, zone.X + zone.Width / 2 };
            for (int bay = 0; bay < 3; bay++)
            {
                double x = (boundaries[bay] + boundaries[bay + 1]) / 2;
                DrawCenteredLabel(graphics, "SẠC " + (bay + 1), Screen(x, zone.Y - zone.Height * .13), text, background,
                    (float)((boundaries[bay + 1] - boundaries[bay]) * scale - 8), (float)(zone.Height * scale * .35), 8.5f);
            }
        }
        // Chỉ vẽ nhãn khi vùng đủ lớn và chữ nằm vừa, tránh chồng chữ khi zoom xa.
        // Các đối tượng GDI tạo tạm được đặt trong using để giải phóng sau mỗi lần vẽ.
        private static void DrawCenteredLabel(Graphics graphics, string text, PointF position, Color color, Color background, float width, float height, float size)
        {
            if (width < 22 || height < 13 || String.IsNullOrEmpty(text)) return;
            using (var font = new Font("Segoe UI", size, FontStyle.Bold))
            {
                Size measured = TextRenderer.MeasureText(graphics, text, font, new Size((int)width, (int)height), TextFormatFlags.NoPadding | TextFormatFlags.NoPrefix);
                if (measured.Width > width || measured.Height > height) return;
                Rectangle box = new Rectangle((int)(position.X - measured.Width / 2.0) - 2, (int)(position.Y - measured.Height / 2.0) - 1, measured.Width + 4, measured.Height + 2);
                using (var brush = new SolidBrush(Color.FromArgb(226, background))) graphics.FillRectangle(brush, box);
                TextRenderer.DrawText(graphics, text, font, box, color, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPadding | TextFormatFlags.NoPrefix);
            }
        }
        // Đổi chuột về tọa độ map để tra feature bên dưới và hiển thị X/Y theo mét ROS.
        private void UpdateHover(Point location)
        {
            if (layout == null) return;
            string robotText = RobotCargoHover(location);
            if (robotText != null)
            {
                if (robotText != hoverText) { hoverText = robotText; mapTooltip.SetToolTip(this, robotText); }
                return;
            }
            PointF world = ScreenToWorld(location); var feature = layout.At(world.X, world.Y);
            string text = feature == null ? "Vị trí trên mặt bằng" : feature.Role == "shelf" ? "Kệ " + feature.Label : String.IsNullOrEmpty(feature.Label) ? "Tường / vách kho" : feature.Label;
            text += String.Format(System.Globalization.CultureInfo.InvariantCulture, "\nX = {0:0.00} m · Y = {1:0.00} m", world.X, world.Y);
            if (text != hoverText) { hoverText = text; mapTooltip.SetToolTip(this, text); }
        }
        // Giải phóng tooltip của map trước khi hủy control.
        protected override void Dispose(bool disposing)
        {
            if (disposing) mapTooltip.Dispose();
            base.Dispose(disposing);
        }
        // Đích nháp dùng nét đứt, đích thật dùng nét liền; mũi tên biểu diễn yaw mong muốn trong hệ map.
        private void DrawTarget(Graphics graphics, MapPose pose, Color color, string text, bool preview)
        {
            PointF p = Screen(pose.X, pose.Y);
            using (var pen = new Pen(color, 2))
            {
                pen.DashStyle = preview ? DashStyle.Dash : DashStyle.Solid;
                graphics.DrawEllipse(pen, p.X - 8, p.Y - 8, 16, 16);
                graphics.DrawLine(pen, p.X - 12, p.Y, p.X + 12, p.Y); graphics.DrawLine(pen, p.X, p.Y - 12, p.X, p.Y + 12);
                pen.DashStyle = DashStyle.Solid; pen.EndCap = LineCap.ArrowAnchor;
                graphics.DrawLine(pen, p, new PointF(p.X + (float)Math.Cos(pose.Yaw) * 32, p.Y - (float)Math.Sin(pose.Yaw) * 32));
            }
            TextRenderer.DrawText(graphics, text, Font, new Point((int)p.X + 14, (int)p.Y - 24), color, BackColor);
        }
        #endregion

    }

    #region Khối A · Canvas, tọa độ, robot, đường đi và dải quyền
    // Pan kéo camera; Goal và InitialPose chọn cùng một pose map nhưng được Form1 gửi bằng loại lệnh khác nhau.
    public enum MapInteractionMode { Pan, Goal, InitialPose }
    #endregion

    #region Khối A · Canvas, tọa độ, robot, đường đi và dải quyền

    // Sự kiện mang bản sao pose nháp từ bản đồ về form để đồng bộ tọa độ và hướng.
    public sealed class PosePreviewEventArgs : EventArgs
    {
        public MapPose Pose { get; private set; }
        public PosePreviewEventArgs(MapPose pose) { Pose = pose; }
    }
    #endregion

}
