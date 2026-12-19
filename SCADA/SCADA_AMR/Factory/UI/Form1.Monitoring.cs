// 04 · Giám sát
// Dựng thẻ và chi tiết robot, đồng hồ vận tốc, pin và biểu đồ. Giao diện đọc snapshot; không tự suy đoán robot đã nhận lệnh.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;
using SCADA_AMR.Controls;
using SCADA_AMR.Models;
using SCADA_AMR.Services;
using SCADA_AMR.Networking;

namespace SCADA_AMR
{
    public partial class Form1
    {
        #region Khối A · Danh sách thẻ robot và màn hình chi tiết
        private readonly Dictionary<string,RobotDataCard> robotCards=new Dictionary<string,RobotDataCard>();
        private Panel overviewHost,detailHost;
        private TableLayoutPanel robotCardGrid;
        private NeedleGauge linearGauge,angularGauge;
        private Label dataTitle,detailCargo,detailRole,detailTraffic,detailWaitCurrent,detailDataSource,detailNavReady;
        private Button dataBackButton;
        private TabControl detailSections;
        private bool showingRobotDetail;
        private string cardCatalog="";
        private int cardColumns, cardRowHeight;
        private bool arrangingCards, cardsNeedScroll;
        private void BuildDataTab()
        {
            var root=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=2,Padding=new Padding(4)};
            root.RowStyles.Add(new RowStyle(SizeType.Absolute,52));root.RowStyles.Add(new RowStyle(SizeType.Percent,100));dataTab.Controls.Add(root);
            var tools=new FlowLayoutPanel{Dock=DockStyle.Fill,WrapContents=false,AutoScroll=true};
            dataBackButton=new RoundBackButton{Name="dataBackButton",Margin=new Padding(0,0,12,0)};dataBackButton.Visible=false;dataBackButton.Click+=(s,e)=>ShowRobotOverview();
            dataTitle=new Label{Name="dataTitle",Text="Dữ liệu đội robot",AutoSize=true,Font=new Font("Segoe UI",14,FontStyle.Bold),Margin=new Padding(6,5,30,0)};
            var trend=DataButton("Xem Trend","dataTrendButton","trend",140);trend.Click+=(s,e)=>{if(showingRobotDetail)ShowRobotTrend();else {mainTabs.SelectedTab=trendTab;RenderTrends();}};
            var stats=DataButton("Xem thống kê","dataStatisticsButton","trend",150);stats.Click+=(s,e)=>ShowRobotAnalytics();
            tools.Controls.AddRange(new Control[]{dataBackButton,dataTitle,trend,stats});root.Controls.Add(tools,0,0);
            var content=new Panel{Dock=DockStyle.Fill};root.Controls.Add(content,0,1);
            overviewHost=new Panel{Name="robotOverviewHost",Dock=DockStyle.Fill,AutoScroll=true};detailHost=new Panel{Name="robotDetailHost",Dock=DockStyle.Fill,Visible=false};content.Controls.AddRange(new Control[]{detailHost,overviewHost});overviewHost.BringToFront();
            robotCardGrid=new TableLayoutPanel{Name="robotCardGrid",Dock=DockStyle.Fill,AutoSize=false,Margin=Padding.Empty};overviewHost.Controls.Add(robotCardGrid);
            overviewHost.SizeChanged+=(s,e)=>ArrangeRobotCards();
            detailSections=new TabControl{Name="robotDetailSections",Dock=DockStyle.Fill};detailHost.Controls.Add(detailSections);
            var specs=new TabPage("Thông số robot"){BackColor=BackColor,AutoScroll=true,Padding=new Padding(6)};
            detailSections.TabPages.Add(specs);
            var details=new TableLayoutPanel{Name="robotDetailGroups",Dock=DockStyle.Top,ColumnCount=2,RowCount=3,AutoSize=true,AutoSizeMode=AutoSizeMode.GrowAndShrink};
            details.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,50));details.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,50));specs.Controls.Add(details);
            var motion=DataGroup(details,0,0,"Vị trí & chuyển động","speed");
            // Hai đồng hồ dùng vận tốc odometry có dấu; không lấy vận tốc đặt cmd_vel.
            var gauges=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=2,RowCount=1,Margin=Padding.Empty};
            gauges.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,50));gauges.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,50));
            linearGauge=new NeedleGauge{Name="linearGauge",Title="Vận tốc thẳng",Unit="m/s",FullScale=.30,Accent=Color.RoyalBlue,Dock=DockStyle.Fill,Margin=new Padding(2)};
            angularGauge=new NeedleGauge{Name="angularGauge",Title="Vận tốc góc",Unit="rad/s",FullScale=1.0,Accent=Color.MediumPurple,Dock=DockStyle.Fill,Margin=new Padding(2)};
            gauges.Controls.Add(linearGauge,0,0);gauges.Controls.Add(angularGauge,1,0);
            int gaugeRow=motion.RowCount++;motion.RowStyles.Add(new RowStyle(SizeType.Absolute,164));motion.Controls.Add(gauges,0,gaugeRow);motion.SetColumnSpan(gauges,2);
            // Tọa độ nằm cùng một hàng dưới hai đồng hồ, chữ lớn và có đơn vị riêng.
            var coordinates=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=3,RowCount=1,Margin=Padding.Empty};
            coordinates.RowStyles.Add(new RowStyle(SizeType.Percent,100));
            for(int i=0;i<3;i++)coordinates.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100f/3));
            coordinates.Controls.Add(CoordinateValue("X · map","xValueLabel",out xValueLabel),0,0);
            coordinates.Controls.Add(CoordinateValue("Y · map","yValueLabel",out yValueLabel),1,0);
            coordinates.Controls.Add(CoordinateValue("Hướng","yawValueLabel",out yawValueLabel),2,0);
            int coordinateRow=motion.RowCount++;motion.RowStyles.Add(new RowStyle(SizeType.Absolute,60));motion.Controls.Add(coordinates,0,coordinateRow);motion.SetColumnSpan(coordinates,2);
            AddDetail(motion,"Chuyển động","movementValueLabel",out movementValueLabel,28);
            var mission=DataGroup(details,1,0,"Nhiệm vụ & điều hướng","route");
            AddDetail(mission,"Phân công","detailRole",out detailRole,48);AddDetail(mission,"Hàng đang mang","detailCargo",out detailCargo,36);
            AddDetail(mission,"Điều hướng","navStateLabel",out navStateLabel,36);
            AddDetail(mission,"Đích hiện tại","targetValueLabel",out targetValueLabel,68);AddDetail(mission,"Hướng tại đích","headingValueLabel",out headingValueLabel,62);
            var battery=DataGroup(details,0,1,"Pin & sạc","battery");BuildBatteryDetails(battery);
            var traffic=DataGroup(details,1,1,"Trạng thái di chuyển","robot");
            AddDetail(traffic,"Điều phối","detailTraffic",out detailTraffic,40);
            AddDetail(traffic,"Lượt chờ giao thông","detailWaitCurrent",out detailWaitCurrent,36);
            AddDetail(traffic,"Nguồn dữ liệu","detailDataSource",out detailDataSource,32);
            AddDetail(traffic,"Nav2","detailNavReady",out detailNavReady,32);
            // Dữ liệu chẩn đoán được thu gọn; các nhãn vẫn đọc cùng snapshot như cũ.
            var technicalHost=new TableLayoutPanel{Name="robotTechnicalHost",Dock=DockStyle.Top,ColumnCount=1,RowCount=2,AutoSize=true,Margin=new Padding(6)};
            technicalHost.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));technicalHost.RowStyles.Add(new RowStyle(SizeType.Absolute,32));technicalHost.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            var toggle=MakeButton("Thông tin kỹ thuật ▸","robotTechnicalToggle",240);technicalHost.Controls.Add(toggle,0,0);
            var technical=new TableLayoutPanel{Name="robotTechnicalDetails",Dock=DockStyle.Top,AutoSize=true,AutoSizeMode=AutoSizeMode.GrowAndShrink,ColumnCount=2,Visible=false};technical.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,144));technical.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));technicalHost.Controls.Add(technical,0,1);
            AddDetail(technical,"Clock mô phỏng","clockValueLabel",out clockValueLabel,32);AddDetail(technical,"Goal ID","goalValueLabel",out goalValueLabel,32);
            toggle.Click+=(s,e)=>{technical.Visible=!technical.Visible;toggle.Text=technical.Visible ? "Thông tin kỹ thuật ▾":"Thông tin kỹ thuật ▸";};
            details.Controls.Add(technicalHost,0,2);details.SetColumnSpan(technicalHost,2);
            StyleRobotSpecifications(details);FitRobotTrafficDetails(traffic);FitRobotTrafficDetails(technical,"robotTechnicalDetails");

        }
        // Clock và Goal ID có hai dòng; không dùng hàng 32 px cố định.
        // Đo chữ theo chiều rộng và font thật để hàng tự giãn khi dữ liệu/DPI đổi.
        private void FitRobotTrafficDetails(TableLayoutPanel table,string name="robotTrafficDetails")
        {
            table.Name=name;bool arranging=false;
            EventHandler fit=(s,e)=>{
                if(arranging||table.ClientSize.Width<=0)return;
                var widths=table.GetColumnWidths();if(widths.Length<2)return;
                arranging=true;
                try{
                    for(int row=0;row<table.RowCount;row++){
                        int height=0;
                        for(int col=0;col<2;col++){
                            var label=table.GetControlFromPosition(col,row) as Label;if(label==null)continue;
                            int width=Math.Max(1,widths[col]-label.Margin.Horizontal-label.Padding.Horizontal);
                            var size=TextRenderer.MeasureText(String.IsNullOrEmpty(label.Text) ? "Ag":label.Text,label.Font,new Size(width,Int32.MaxValue),TextFormatFlags.WordBreak|TextFormatFlags.TextBoxControl);
                            height=Math.Max(height,size.Height+label.Margin.Vertical+label.Padding.Vertical+(int)Math.Ceiling(8*DeviceDpi/96f));
                        }
                        var style=table.RowStyles[row];
                        if(style.SizeType!=SizeType.Absolute||Math.Abs(style.Height-height)>.5f){style.SizeType=SizeType.Absolute;style.Height=height;}
                    }
                }finally{arranging=false;}
            };
            foreach(var label in table.Controls.OfType<Label>()){label.TextChanged+=fit;label.FontChanged+=fit;}
            table.SizeChanged+=fit;fit(null,EventArgs.Empty);
        }
        // Kiểu chữ chỉ áp dụng trong tab Thông số robot: nhãn nhẹ, giá trị đậm.
        // Tọa độ và phần trăm pin lớn hơn để đọc nhanh; các nhóm dùng cùng Segoe UI.
        private void StyleRobotSpecifications(Control parent)
        {
            foreach(Control child in parent.Controls){
                if(child is GroupBox)child.Font=new Font("Segoe UI",10.5f,FontStyle.Bold);
                var label=child as Label;
                if(label!=null){
                    bool caption=label.Name.EndsWith("Caption");
                    float size=caption ? 10.5f:11.5f;
                    if(label==xValueLabel||label==yValueLabel||label==yawValueLabel)size=14;
                    if(label==batteryValueLabel)size=18;
                    if(label==goalValueLabel)size=10.5f;
                    label.Font=new Font("Segoe UI",size,caption||label==goalValueLabel ? FontStyle.Regular:FontStyle.Bold);
                    label.AutoEllipsis=true;
                }
                StyleRobotSpecifications(child);
            }
        }
        private Control CoordinateValue(string caption,string name,out Label value)
        {
            var cell=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=2,Margin=new Padding(2)};
            cell.RowStyles.Add(new RowStyle(SizeType.Absolute,22));cell.RowStyles.Add(new RowStyle(SizeType.Percent,100));
            cell.Controls.Add(new Label{Name=name+"Caption",Text=caption,Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleCenter,ForeColor=Color.SlateGray},0,0);
            value=new Label{Name=name,Text="—",Dock=DockStyle.Fill,AutoEllipsis=true,Font=new Font("Segoe UI",14,FontStyle.Bold),TextAlign=ContentAlignment.MiddleCenter};cell.Controls.Add(value,0,1);return cell;
        }
        private Button DataButton(string label,string name,string icon,int width)
        {var button=MakeButton(label,name,width);button.Image=UiIcons.Create(icon,Color.RoyalBlue);button.TextImageRelation=TextImageRelation.ImageBeforeText;button.Disposed+=(s,e)=>{if(button.Image!=null)button.Image.Dispose();};return button;}
        private TableLayoutPanel DataGroup(TableLayoutPanel root,int col,int row,string title,string icon)
        {
            var group=new GroupBox{Text=title.Replace("&","&&"),Dock=DockStyle.Fill,AutoSize=true,AutoSizeMode=AutoSizeMode.GrowAndShrink,Padding=new Padding(10,22,10,10),Margin=new Padding(6)};
            group.Paint+=(s,e)=>{var saved=e.Graphics.Save();e.Graphics.TranslateTransform(group.Width-36,0);UiIcons.Draw(e.Graphics,icon,Color.RoyalBlue);e.Graphics.Restore(saved);};
            var body=new TableLayoutPanel{Dock=DockStyle.Top,ColumnCount=2,AutoSize=true,AutoSizeMode=AutoSizeMode.GrowAndShrink};
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,144));body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));group.Controls.Add(body);root.Controls.Add(group,col,row);
            return body;
        }
        // Chỉ hiển thị lượt WAIT đang diễn ra; không đưa số cộng dồn vào màn hình trực tiếp.
        private void RenderCurrentWait()
        {
            if(detailWaitCurrent==null)return;
            var c=fleetClient==null||!fleetClient.IsRunning ? null:fleetClient.Connections.FirstOrDefault(r=>r.RobotId==SelectedRobotId);
            var control=c==null ? null:c.Control.Snapshot;var traffic=control==null||!control.IsFresh ? null:control.Traffic;
            var seconds=LiveWait(SelectedRobotId);bool valid=seconds.HasValue;bool waiting=valid&&traffic.WaitMode=="WAIT"&&traffic.WaitId!=null;
            SetValue(detailWaitCurrent,!valid ? "—":waiting ? WaitSeconds(seconds):"Không chờ giao thông",valid);
            string state="Chưa đủ dữ liệu điều phối";
            if(valid){state=waiting ? "Chờ giao thông":traffic.WaitMode=="WAIT" ? (traffic.HoldCause=="planning" ? "Chờ lập đường":"Tạm dừng / chưa xác nhận nhường") :traffic.WaitMode=="SLOW" ? "Di chuyển chậm":traffic.WaitMode=="IDLE" ? "Không có chuyến":"Được phép di chuyển";if(waiting&&!String.IsNullOrEmpty(traffic.BlockingRobot))state+=" · nhường "+traffic.BlockingRobot;}
            SetValue(detailTraffic,state,valid);
            var t=c==null ? null:c.Telemetry.Telemetry;var p=t==null ? null:t.Packet;
            bool fresh=p!=null&&SourceFresh(t,p.Pose.State,p.Pose.AgeMilliseconds)&&SourceFresh(t,p.Velocity.State,p.Velocity.AgeMilliseconds);
            SetValue(detailDataSource,p==null ? "Chưa có dữ liệu":fresh ? "Dữ liệu mới":"Dữ liệu cũ / chưa hợp lệ",fresh);
        }
        private string[] DataRobotIds()
        {
            if(fleetClient==null)return new string[0];if(!fleetClient.IsRunning)return new[]{"robot_1"};var catalog=fleetClient.Catalog;
            return (catalog.Length==0 ? fleetClient.Connections.Select(r=>r.RobotId) : catalog.Where(r=>r.Enabled).Select(r=>r.Id)).OrderBy(id=>id,StringComparer.Ordinal).ToArray();
        }
        private void ArrangeRobotCards()
        {
            if(arrangingCards || overviewHost.ClientSize.Width<=0 || overviewHost.ClientSize.Height<=0)return;
            float dpi=DeviceDpi/96f;
            int columns=overviewHost.ClientSize.Width/dpi>=1000 ? 3 : overviewHost.ClientSize.Width/dpi>=700 ? 2 : 1;
            int rows=Math.Max(1,(robotCards.Count+columns-1)/columns);
            // Margin cũng chiếm chỗ trong ô. Không đặt chiều cao tối thiểu lớn hơn phần còn lại của ô.
            int margin=robotCards.Count==0 ? (int)(16*dpi) : robotCards.Values.First().Margin.Vertical;
            int minimumRow=(int)Math.Ceiling(232*dpi)+margin;
            bool scroll=overviewHost.ClientSize.Height/rows<minimumRow;
            int rowHeight=scroll ? (int)Math.Ceiling(270*dpi)+margin : overviewHost.ClientSize.Height/rows;
            if(cardColumns==columns && cardRowHeight==rowHeight && cardsNeedScroll==scroll && robotCardGrid.Controls.Count==robotCards.Count)return;
            arrangingCards=true;
            try
            {
                cardColumns=columns;cardRowHeight=rowHeight;cardsNeedScroll=scroll;
                robotCardGrid.SuspendLayout();
                overviewHost.AutoScroll=scroll;
                if(!scroll)overviewHost.AutoScrollPosition=Point.Empty;
                robotCardGrid.Dock=scroll ? DockStyle.Top : DockStyle.Fill;
                if(scroll)robotCardGrid.Height=rowHeight*rows;
                robotCardGrid.Controls.Clear();robotCardGrid.ColumnStyles.Clear();robotCardGrid.RowStyles.Clear();
                robotCardGrid.ColumnCount=columns;robotCardGrid.RowCount=rows;
                for(int i=0;i<columns;i++)robotCardGrid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100f/columns));
                for(int i=0;i<rows;i++)robotCardGrid.RowStyles.Add(scroll ? new RowStyle(SizeType.Absolute,rowHeight) : new RowStyle(SizeType.Percent,100f/rows));
                int k=0;foreach(var pair in robotCards.OrderBy(p=>p.Key,StringComparer.Ordinal))
                {pair.Value.Dock=DockStyle.Fill;robotCardGrid.Controls.Add(pair.Value,k%columns,k/columns);k++;}
            }
            finally {robotCardGrid.ResumeLayout();arrangingCards=false;}
        }
        private void OpenRobotDetails(string id)
        {
            // Catalog có thể vừa đến trước nhịp UI 100 ms: đồng bộ selector trước khi chọn thẻ.
            RenderControl();
            for(int i=0;i<robotSelector.Items.Count;i++)if(((RobotInfo)robotSelector.Items[i]).Id==id){robotSelector.SelectedIndex=i;break;}
            if(SelectedRobotId!=id)return;
            showingRobotDetail=true;dataBackButton.Visible=true;dataTitle.Text=id;overviewHost.Visible=false;detailHost.Visible=true;detailHost.BringToFront();detailSections.SelectedIndex=0;
            RenderDataDashboard();
        }
        private void ShowRobotOverview()
        {showingRobotDetail=false;dataBackButton.Visible=false;dataTitle.Text="Dữ liệu đội robot";detailHost.Visible=false;overviewHost.Visible=true;overviewHost.BringToFront();RenderDataDashboard();}
        // Không suy ra robot rảnh từ v=0: robot có thể đang chờ quyền, sạc hoặc thực hiện dịch vụ.
        private void TaskSummary(string id,out string role,out string route,out string cargo,out bool fresh)
        {
            role="Chưa phân công";route="Không có đích";cargo="Chưa có dữ liệu hàng";fresh=false;
            if(IsFactoryLayout && factorySnapshot!=null)
            {
                fresh=FactoryFresh;var r=factorySnapshot.Robots.FirstOrDefault(x=>x.RobotId==id);
                if(r!=null){role=FactoryRoles.Name(r.Role);if(r.TaskId!=null)route=(r.Source ?? "—")+" → "+(r.Destination ?? "—");}
                int i=Array.IndexOf(factorySnapshot.RobotIds,id);if(i>=0 && i<factorySnapshot.Cargo.Length)cargo=factorySnapshot.Cargo[i]>0 ? "1 kiện" : "Không mang hàng";
            }
            else if(loadedLayout!=null && loadedLayout.LayoutId=="regular" && warehouseSnapshot!=null)
            {
                fresh=WarehouseFresh;var r=warehouseSnapshot.Robots.FirstOrDefault(x=>x.RobotId==id);
                if(r!=null){role=WarehouseRoles.Name(r.Role);route=r.Station ?? "Không có đích";cargo=r.Load>0 ? "1 kiện" : "Không mang hàng";}
            }
        }
        private void RenderDataDashboard()
        {
            if(closing || fleetClient==null || overviewHost==null)return;
            var ids=DataRobotIds();string key=String.Join("|",ids);
            if(cardCatalog!=key)
            {
                foreach(var id in robotCards.Keys.Where(id=>!ids.Contains(id)).ToArray()){var old=robotCards[id];robotCardGrid.Controls.Remove(old);old.Dispose();robotCards.Remove(id);}
                foreach(var id in ids)if(!robotCards.ContainsKey(id))
                {var card=new RobotDataCard{Name="robotCard_"+id,RobotId=id,RobotColor=WarehouseMapControl.RobotColor(id),AccessibleName="Chi tiết "+id};string captured=id;card.Click+=(s,e)=>OpenRobotDetails(captured);robotCards[id]=card;}
                cardCatalog=key;cardColumns=0;ArrangeRobotCards();SyncTrendRobots(ids);
            }
            foreach(var id in ids)
            {
                var connection=fleetClient.GetRobot(id);if(connection==null)continue;
                var snapshot=connection.Telemetry.Telemetry;var p=snapshot.Packet;var control=connection.Control==null ? null : connection.Control.Snapshot;
                var card=robotCards[id];card.Fresh=snapshot.IsFresh;
                card.SourceVelocityFresh=p!=null && SourceFresh(snapshot,p.Velocity.State,p.Velocity.AgeMilliseconds);
                card.SourceBatteryFresh=BatteryFresh(snapshot);var battery=p==null ? null : p.Battery;
                card.VelocityText=p==null || !p.Velocity.Linear.HasValue ? "—" : p.Velocity.Linear.Value.ToString("0.00")+" m/s";
                card.BatteryPercent=battery==null ? null : battery.Percent;card.BatteryText=battery==null || !battery.Percent.HasValue ? "—" : battery.Percent.Value.ToString("0.0")+"%";
                card.QualityText=p==null ? "Chưa có dữ liệu" : snapshot.IsFresh ? "Dữ liệu mới" : "Dữ liệu cũ";
                string role,route,cargo;bool taskFresh;TaskSummary(id,out role,out route,out cargo,out taskFresh);
                card.RoleText=role;card.TargetText=control!=null && control.Target!=null ? (String.IsNullOrEmpty(control.Target.Label) ? String.Format("{0:0.00}; {1:0.00} m",control.Target.X,control.Target.Y) : control.Target.Label) : route;
                card.CargoText=cargo+(taskFresh || cargo=="Chưa có dữ liệu hàng" ? "" : " · chưa xác minh");
                bool controlFresh=control!=null && control.IsFresh;
                card.StateText=!snapshot.IsFresh ? (p==null ? "Chưa có dữ liệu" : "Dữ liệu cũ") : !controlFresh ? "Chờ trạng thái điều khiển" : NavigationText(control.State);
                if(controlFresh && control.Traffic!=null && control.Traffic.IsFresh && (control.Traffic.State=="queued" || control.Traffic.State=="blocked"))card.StateText="Chờ nhường đường";
                if(BatteryFresh(snapshot) && battery.Phase!="working" && battery.Phase!="ready")card.StateText=BatteryPhase(battery);
                if(!controlFresh && control!=null && control.Target!=null)card.TargetText+=" · dữ liệu cũ";
                if(mainTabs.SelectedTab==dataTab && !showingRobotDetail)card.Invalidate();
                if(id==SelectedRobotId)
                {dataTitle.Text=showingRobotDetail ? id : "Dữ liệu đội robot";detailRole.Text=role+(taskFresh ? "" : " · chưa xác minh");detailCargo.Text=card.CargoText;RenderCurrentWait();}
            }
        }
        #endregion

        #region Khối B · Bộ chọn và vẽ trend vận tốc/pin
        private readonly RobotTrendHistory trendHistory=new RobotTrendHistory();
        private readonly Dictionary<string,CheckBox> trendChecks=new Dictionary<string,CheckBox>();
        private FlowLayoutPanel trendRobots;
        private TabControl trendTypes;
        private RobotTrendChart linearTrend,angularTrend,batteryTrend;
        private ComboBox trendWindow;
        private Button pauseTrend;
        private bool trendPaused,syncingTrendWindow;
        private int velocityWindowIndex,batteryWindowIndex;
        private static readonly string[] VelocityWindowLabels=new[]{"2 phút","5 phút","10 phút"};
        private static readonly double[] VelocityWindowSeconds=new double[]{120,300,600};
        private static readonly string[] BatteryWindowLabels=new[]{"1 giờ","3 giờ","6 giờ","12 giờ"};
        private static readonly double[] BatteryWindowSeconds=new double[]{3600,10800,21600,43200};
        private Dictionary<string,RobotTrendSample[]> frozenTrends,frozenBatteryTrends;
        private double frozenAt;
        private void SyncTrendWindowOptions()
        {
            if(trendWindow==null || trendTypes==null)return;
            bool isBattery=trendTypes.SelectedIndex==1;
            var labels=isBattery ? BatteryWindowLabels : VelocityWindowLabels;
            int targetIndex=isBattery ? batteryWindowIndex : velocityWindowIndex;
            if(targetIndex<0 || targetIndex>=labels.Length)targetIndex=0;
            syncingTrendWindow=true;
            try
            {
                trendWindow.BeginUpdate();
                trendWindow.Items.Clear();
                trendWindow.Items.AddRange(labels);
                trendWindow.SelectedIndex=targetIndex;
                trendWindow.EndUpdate();
            }
            finally { syncingTrendWindow=false; }
        }
        private void BuildTrendTab()
        {
            var root=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=4,Padding=new Padding(8)};
            root.RowStyles.Add(new RowStyle(SizeType.Absolute,48));root.RowStyles.Add(new RowStyle(SizeType.Absolute,49));root.RowStyles.Add(new RowStyle(SizeType.Percent,100));root.RowStyles.Add(new RowStyle(SizeType.Absolute,45));trendTab.Controls.Add(root);
            var toolbar=new FlowLayoutPanel{Dock=DockStyle.Fill,WrapContents=false};
            var title=new Label{Text="Trend dữ liệu robot",AutoSize=true,Font=new Font(Font,FontStyle.Bold),Margin=new Padding(0,8,30,0)};
            trendWindow=new ComboBox{Name="trendWindow",DropDownStyle=ComboBoxStyle.DropDownList,Width=125};trendWindow.Items.AddRange(VelocityWindowLabels);trendWindow.SelectedIndex=0;
            pauseTrend=MakeButton("Tạm dừng xem","pauseTrendButton",145);
            pauseTrend.Click+=(s,e)=>{trendPaused=!trendPaused;if(trendPaused){frozenTrends=trendHistory.Snapshot();frozenBatteryTrends=trendHistory.BatterySnapshot();frozenAt=RobotTrendHistory.Now;}pauseTrend.Text=trendPaused ? "Tiếp tục xem" : "Tạm dừng xem";RenderTrends();};
            var all=MakeButton("Chọn tất cả","allTrendRobots",125);all.Click+=(s,e)=>{foreach(var check in trendChecks.Values)check.Checked=true;RenderTrends();};
            toolbar.Controls.AddRange(new Control[]{title,trendWindow,pauseTrend,all});root.Controls.Add(toolbar,0,0);
            trendRobots=new FlowLayoutPanel{Name="trendRobotFilters",Dock=DockStyle.Fill,WrapContents=false,AutoScroll=true};root.Controls.Add(trendRobots,0,1);
            trendTypes=new TabControl{Name="trendTypes",Dock=DockStyle.Fill};var velocity=new TabPage("Vận tốc"){Name="velocityTrendTab",BackColor=BackColor};var battery=new TabPage("Pin"){Name="batteryTrendTab",BackColor=BackColor};trendTypes.TabPages.AddRange(new[]{velocity,battery});root.Controls.Add(trendTypes,0,2);
            var plots=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=2,RowCount=1};plots.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,50));plots.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,50));velocity.Controls.Add(plots);
            linearTrend=new RobotTrendChart{Name="linearTrend",Dock=DockStyle.Fill,Margin=new Padding(5),Metric="linear",Title="Vận tốc thẳng v",Unit="m/s"};
            angularTrend=new RobotTrendChart{Name="angularTrend",Dock=DockStyle.Fill,Margin=new Padding(5),Metric="angular",Title="Vận tốc góc ω",Unit="rad/s"};plots.Controls.Add(linearTrend,0,0);plots.Controls.Add(angularTrend,1,0);
            batteryTrend=new RobotTrendChart{Name="batteryTrend",Dock=DockStyle.Fill,Metric="battery",Title="Dung lượng pin",Unit="%"};battery.Controls.Add(batteryTrend);
            root.Controls.Add(new Label{Text="Vận tốc: mẫu 1 Hz (2–10 phút) · Pin: mẫu 10 giây (1–12 giờ) · Mất dữ liệu: ngắt nét. Tạm dừng xem không dừng robot.",Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleLeft,ForeColor=Color.SlateGray},0,3);
            trendWindow.SelectedIndexChanged+=(s,e)=>{if(syncingTrendWindow)return;if(trendTypes.SelectedIndex==1)batteryWindowIndex=Math.Max(0,trendWindow.SelectedIndex);else velocityWindowIndex=Math.Max(0,trendWindow.SelectedIndex);RenderTrends();};
            trendTypes.SelectedIndexChanged+=(s,e)=>{SyncTrendWindowOptions();RenderTrends();};
            mainTabs.SelectedIndexChanged+=(s,e)=>{RenderDataDashboard();RenderTrends();};
        }
        private void SyncTrendRobots(string[] ids)
        {
            foreach(var id in trendChecks.Keys.Where(id=>!ids.Contains(id)).ToArray())
            {var check=trendChecks[id];trendRobots.Controls.Remove(check);check.Dispose();trendChecks.Remove(id);}
            foreach(var id in ids)
            {
                if(trendChecks.ContainsKey(id))continue;
                var check=new CheckBox{Name="trend_"+id,Text=id,Checked=true,AutoSize=true,ForeColor=WarehouseMapControl.RobotColor(id),Margin=new Padding(10,10,25,0)};
                // Chú thích màu dùng đúng palette của đường Trend, độc lập màu tải hàng trên map.
                var swatch=new Bitmap(26,14);
                using(var graphics=Graphics.FromImage(swatch))
                using(var pen=new Pen(WarehouseMapControl.RobotColor(id),3))
                {
                    graphics.SmoothingMode=System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
                    graphics.DrawLine(pen,2,7,24,7);
                }
                check.Image=swatch;check.ImageAlign=ContentAlignment.MiddleLeft;
                check.TextImageRelation=TextImageRelation.ImageBeforeText;
                check.Disposed+=(s,e)=>swatch.Dispose();
                check.CheckedChanged+=(s,e)=>RenderTrends();trendChecks[id]=check;trendRobots.Controls.Add(check);
            }
        }
        private void RenderTrends()
        {
            if(closing || mainTabs.SelectedTab!=trendTab || linearTrend==null)return;
            var data=trendPaused ? frozenTrends : trendHistory.Snapshot();
            double now=trendPaused ? frozenAt : RobotTrendHistory.Now;
            var selected=new HashSet<string>(trendChecks.Where(p=>p.Value.Checked).Select(p=>p.Key));
            double vSec=VelocityWindowSeconds[Math.Max(0,Math.Min(velocityWindowIndex,VelocityWindowSeconds.Length-1))];
            double bSec=BatteryWindowSeconds[Math.Max(0,Math.Min(batteryWindowIndex,BatteryWindowSeconds.Length-1))];
            foreach(var chart in new[]{linearTrend,angularTrend})
            {chart.Samples=data;chart.Selected=selected;chart.EndAt=now;chart.WindowSeconds=vSec;chart.MaxGapSeconds=2.5;if(chart.Visible)chart.Invalidate();}
            batteryTrend.Samples=trendPaused ? frozenBatteryTrends : trendHistory.BatterySnapshot();
            batteryTrend.Selected=selected;batteryTrend.EndAt=now;batteryTrend.WindowSeconds=bSec;
            batteryTrend.MaxGapSeconds=RobotTrendHistory.BatterySampleIntervalSeconds*2.5;
            if(batteryTrend.Visible)batteryTrend.Invalidate();
        }
        private void ShowRobotTrend()
        {
            SyncTrendRobots(DataRobotIds());foreach(var pair in trendChecks)pair.Value.Checked=pair.Key==SelectedRobotId;
            mainTabs.SelectedTab=trendTab;RenderTrends();
        }
        #endregion

        #region Khối C · Nhãn pin, trạng thái sạc và quãng đường ước tính
        private Label batteryValueLabel, batteryPhaseLabel, batteryChargerLabel;
        private ProgressBar batteryProgressBar;

        private void BuildBatteryDetails(TableLayoutPanel details)
        {
            // Nhóm Pin & sạc trong chi tiết robot; phần trăm nguồn được giữ riêng với trạng thái sạc.
            AddDetail(details, "Pin", "batteryValueLabel", out batteryValueLabel, 40);
            batteryValueLabel.Font=new Font("Segoe UI",18,FontStyle.Bold);batteryValueLabel.TextAlign=ContentAlignment.MiddleLeft;
            int row = details.RowCount++;
            details.RowStyles.Add(new RowStyle(SizeType.Absolute, 28));
            batteryProgressBar = new ProgressBar { Name = "batteryProgressBar", Dock = DockStyle.Fill,
                Minimum = 0, Maximum = 1000, Margin = new Padding(0, 4, 0, 8) };
            details.Controls.Add(batteryProgressBar, 0, row); details.SetColumnSpan(batteryProgressBar, 2);
            AddDetail(details, "Trạng thái pin", "batteryPhaseLabel", out batteryPhaseLabel, 30);
            AddDetail(details, "Trạm / thời gian", "batteryChargerLabel", out batteryChargerLabel, 44);
            batteryPhaseLabel.Font=batteryChargerLabel.Font=new Font("Segoe UI",11);
        }

        private static bool BatteryFresh(TelemetrySnapshot snapshot)
        {
            return snapshot != null && snapshot.IsFresh && snapshot.Packet != null &&
                snapshot.Packet.Battery != null && snapshot.Packet.Battery.State == "fresh";
        }

        private static string BatteryPhase(BatteryTelemetry battery)
        {
            if (battery == null) return "Chưa có dữ liệu pin";
            switch (battery.Phase)
            {
                case "low": return "Pin thấp";
                case "stopping": return "Dừng chuyến lấy hàng để về sạc";
                case "finishing_delivery": return "Giao xong hàng rồi về sạc";
                case "returning": return "Đang về trạm sạc";
                case "starting_charge": return "Đang xác nhận sạc";
                case "charging": return battery.ReadySeconds > 0 ? "Đang sạc · chưa đủ 60 giây" : "Đang sạc · có thể nhận việc";
                case "releasing": return "Đang ngắt sạc";
                case "ready": return "Đủ pin · sẵn sàng";
                case "fault": return BatteryReason(battery.Reason);
                default: return "Đang sử dụng pin";
            }
        }

        private static string BatteryReason(string reason)
        {
            switch (reason)
            {
                case "battery_insufficient_delivery": return "Không đủ pin để giao hàng và về sạc";
                case "charger_navigation_failed": return "Không đến được trạm sạc";
                case "charger_service_unavailable": return "Chưa kết nối bộ sạc";
                case "not_docked_or_source_missing": return "Chưa xác nhận đúng vị trí sạc";
                default: return "Cần kiểm tra pin và trạm sạc";
            }
        }

        private void RenderBattery(TelemetrySnapshot snapshot)
        {
            var battery = snapshot == null || snapshot.Packet == null ? null : snapshot.Packet.Battery;
            bool fresh = BatteryFresh(snapshot);
            batteryValueLabel.Text = battery == null || !battery.Percent.HasValue ? "—" :
                battery.Percent.Value.ToString("0.0") + "%" + (fresh ? "" : " · dữ liệu cũ");
            Color color = !fresh ? MissingColor : battery.Percent < 20 ? Color.Firebrick :
                battery.Percent < 40 ? WarningColor : HealthyColor;
            batteryValueLabel.ForeColor = color;
            batteryProgressBar.Enabled = fresh;
            batteryProgressBar.Value = battery == null || !battery.Percent.HasValue ? 0 :
                Math.Max(0, Math.Min(1000, (int)Math.Round(battery.Percent.Value * 10)));
            batteryPhaseLabel.Text = BatteryPhase(battery); batteryPhaseLabel.ForeColor = color;
            string time = battery == null ? "—" : battery.Charger;
            if (battery != null && battery.Phase == "charging")
                time += String.Format(" · đã sạc {0:0}s\n{1}", battery.ChargeSeconds,
                    battery.ReadySeconds > 0 ? String.Format("Còn {0:0}s để nhận việc", battery.ReadySeconds) : "Chờ nhiệm vụ phù hợp hoặc sạc đầy");
            else if (battery != null && battery.RangeMeters.HasValue)
                time += String.Format(" · còn khoảng {0:0} m", battery.RangeMeters.Value);
            batteryChargerLabel.Text = time; batteryChargerLabel.ForeColor = fresh ? ForeColor : MissingColor;
        }
        #endregion

    }

}
