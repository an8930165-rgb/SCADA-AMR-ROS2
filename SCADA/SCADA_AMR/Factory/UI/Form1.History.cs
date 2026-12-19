// 06 · Lịch sử và báo cáo
// Ghép lịch sử chuyến tay/Auto, sự kiện và cảnh báo; lọc dữ liệu đang xem và xuất ba loại báo cáo Excel.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Text.RegularExpressions;
using System.Windows.Forms;
using SCADA_AMR.Controls;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Threading.Tasks;
using SCADA_AMR.Models;
using SCADA_AMR.Services;
using ReportEvent=SCADA_AMR.Services.EventHistoryRecord;

namespace SCADA_AMR
{
    public partial class Form1
    {
        #region Khối A · Tab lịch sử/cảnh báo và bộ lọc theo robot
        private TabPage historyTab;
        private TabControl historySections;
        private ComboBox tripRobotFilter,tripModeFilter,tripResultFilter,eventRobotFilter,eventLevelFilter,eventGroupFilter;
        private TextBox tripSearch,eventSearch;
        private ComboBox eventSessionFilter;
        private Label eventStorageLabel;
        private Button olderEventsButton,newerEventsButton;
        private int eventPage;
        private const int EventsPerPage=500;
        private Label tripCountLabel,eventCountsLabel;
        private bool reportFilterBinding,reportEventsDirty=true,historyTripsDirty=true;
        private ComboBox HistoryFilter(FlowLayoutPanel row,string caption,string name,int width,params string[] options)
        {
            row.Controls.Add(new Label{Text=caption,AutoSize=true,Margin=new Padding(8,10,5,0)});
            var box=new ComboBox{Name=name,DropDownStyle=ComboBoxStyle.DropDownList,Width=width,Margin=new Padding(0,5,6,0)};
            box.Items.AddRange(options);box.SelectedIndex=0;row.Controls.Add(box);return box;
        }
        private static TableLayoutPanel HistoryPage(TabPage page,out FlowLayoutPanel filters,out Label count)
        {
            var root=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=4,Padding=new Padding(4)};
            root.RowStyles.Add(new RowStyle(SizeType.Absolute,52));root.RowStyles.Add(new RowStyle(SizeType.Absolute,30));
            root.RowStyles.Add(new RowStyle(SizeType.Percent,100));root.RowStyles.Add(new RowStyle(SizeType.Absolute,30));page.Controls.Add(root);
            filters=new FlowLayoutPanel{Dock=DockStyle.Fill,WrapContents=false,AutoScroll=true};root.Controls.Add(filters,0,0);
            count=new Label{Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleLeft,ForeColor=Color.FromArgb(51,86,115),Padding=new Padding(6,0,0,0)};root.Controls.Add(count,0,1);
            return root;
        }
        private void BuildHistoryTab()
        {
            historyTab=new TabPage("Lịch sử & cảnh báo"){Name="historyTab",BackColor=Color.White,Padding=new Padding(8)};
            mainTabs.TabPages.Add(historyTab);
            historySections=new TabControl{Name="historySections",Dock=DockStyle.Fill,Padding=new Point(16,6)};historyTab.Controls.Add(historySections);
            var trips=new TabPage("Lịch sử chuyến"){Name="tripHistoryPage",BackColor=Color.White};
            var events=new TabPage("Sự kiện & cảnh báo"){Name="eventHistoryPage",BackColor=Color.White};historySections.TabPages.AddRange(new[]{trips,events});
            FlowLayoutPanel tools;var grid=HistoryPage(trips,out tools,out tripCountLabel);
            tripRobotFilter=HistoryFilter(tools,"Robot","tripRobotFilter",125,"Toàn đội");
            tripModeFilter=HistoryFilter(tools,"Chế độ","tripModeFilter",110,"Tất cả","Auto","Thủ công");
            tripResultFilter=HistoryFilter(tools,"Kết quả","tripResultFilter",145,"Tất cả","Hoàn thành","Đang chạy","Tạm dừng","Đã hủy","Lỗi","Chưa xác định");
            tools.Controls.Add(new Label{Text="Tìm",AutoSize=true,Margin=new Padding(8,10,0,0)});
            tripSearch=new TextBox{Name="tripSearch",Width=200,MaxLength=120,Margin=new Padding(5,5,8,0)};tripSearch.AccessibleName="Tìm hành trình hoặc đích";tools.Controls.Add(tripSearch);
            exportTripsButton=ExcelButton("Xuất lịch sử","exportTripsButton",165);tools.Controls.Add(exportTripsButton);
            tripListView=ReportList("tripListView",new[]{"STT","Robot","Chế độ","Hành trình / đích","Bắt đầu","Kết thúc","Thời lượng","Kết quả"},3);
            ((BrightReportList)tripListView).ColumnWeights=new[]{.04,.08,.07,.25,.17,.17,.10,.12};grid.Controls.Add(tripListView,0,2);
            persistenceLabel=new Label{Name="persistenceLabel",Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleLeft,ForeColor=Color.SlateGray,Padding=new Padding(6,0,0,0)};grid.Controls.Add(persistenceLabel,0,3);
            grid=HistoryPage(events,out tools,out eventCountsLabel);
            eventSessionFilter=HistoryFilter(tools,"Phiên","eventSessionFilter",170,"Tất cả các phiên","Phiên SCADA hiện tại");
            eventRobotFilter=HistoryFilter(tools,"Robot","eventRobotFilter",125,"Toàn đội");
            eventLevelFilter=HistoryFilter(tools,"Mức độ","eventLevelFilter",135,"Tất cả","Cảnh báo","Lỗi","Thông tin");
            eventGroupFilter=HistoryFilter(tools,"Nhóm","eventGroupFilter",210,"Tất cả","Giao thông & phục hồi","Pin & sạc","Kết nối & dữ liệu","Hệ thống");
            tools.Controls.Add(new Label{Text="Tìm",AutoSize=true,Margin=new Padding(8,10,0,0)});
            eventSearch=new TextBox{Name="eventSearch",Width=200,MaxLength=120,Margin=new Padding(5,5,8,0)};eventSearch.AccessibleName="Tìm nội dung sự kiện";tools.Controls.Add(eventSearch);
            exportEventsButton=ExcelButton("Xuất sự kiện","exportEventsButton",165);exportEventsButton.Click+=async(s,e)=>await ExportReport("Su_kien_toan_doi",EventsSheet());tools.Controls.Add(exportEventsButton);
            eventListView=ReportList("eventListView",new[]{"STT","Thời gian","Robot","Mức độ","Nhóm","Nội dung"},5);((BrightReportList)eventListView).ColumnWeights=new[]{.04,.16,.09,.10,.20,.41};eventListView.ShowItemToolTips=true;grid.Controls.Add(eventListView,0,2);
            var navigation=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=3,RowCount=1,Margin=Padding.Empty};
            navigation.RowStyles.Add(new RowStyle(SizeType.Percent,100));
            navigation.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));navigation.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,100));navigation.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,100));
            eventStorageLabel=new Label{Name="eventStorageLabel",Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleLeft,ForeColor=Color.SlateGray,AutoEllipsis=true,Margin=Padding.Empty};
            newerEventsButton=MakeButton("Mới hơn","newerEventsButton",94);olderEventsButton=MakeButton("Cũ hơn","olderEventsButton",94);
            newerEventsButton.Dock=olderEventsButton.Dock=DockStyle.Fill;newerEventsButton.Margin=olderEventsButton.Margin=Padding.Empty;
            navigation.Controls.Add(eventStorageLabel,0,0);navigation.Controls.Add(newerEventsButton,1,0);navigation.Controls.Add(olderEventsButton,2,0);grid.Controls.Add(navigation,0,3);
            newerEventsButton.Click+=(s,e)=>{if(eventPage>0)eventPage--;RefreshHistoryEvents();};olderEventsButton.Click+=(s,e)=>{eventPage++;RefreshHistoryEvents();};
            foreach(var filter in new[]{tripRobotFilter,tripModeFilter,tripResultFilter})filter.SelectedIndexChanged+=(s,e)=>{if(!reportFilterBinding)RefreshTrips();};
            foreach(var filter in new[]{eventSessionFilter,eventRobotFilter,eventLevelFilter,eventGroupFilter})filter.SelectedIndexChanged+=(s,e)=>{if(!reportFilterBinding){eventPage=0;RefreshHistoryEvents();}};
            tripSearch.TextChanged+=(s,e)=>RefreshTrips();eventSearch.TextChanged+=(s,e)=>{eventPage=0;RefreshHistoryEvents();};
            mainTabs.SelectedIndexChanged+=(s,e)=>{if(mainTabs.SelectedTab==historyTab){RefreshTrips();RefreshHistoryEvents();}};
            historySections.SelectedIndexChanged+=(s,e)=>{if(historySections.SelectedIndex==2)RefreshHistoryEvents();else if(historySections.SelectedIndex==0)RefreshTrips();};
        }
        private static string FilterValue(ComboBox box){return box==null || box.SelectedIndex<=0 ? null : box.SelectedItem.ToString();}
        private void SyncHistoryRobots()
        {
            if(tripRobotFilter==null)return;
            var ids=TripRows(null).Select(r=>r.Robot).Concat(reportEvents.Select(e=>e.Robot)).Concat(DataRobotIds())
                .Where(r=>r!=null && r.StartsWith("robot_",StringComparison.Ordinal)).Distinct().OrderBy(r=>r).ToArray();
            reportFilterBinding=true;
            try{foreach(var box in new[]{tripRobotFilter,eventRobotFilter})foreach(string id in ids)if(!box.Items.Contains(id))box.Items.Add(id);}
            finally{reportFilterBinding=false;}
        }
        private static string ResultGroup(string result)
        {
            if(result.Contains("Hoàn thành"))return "Hoàn thành";
            if(result.Contains("hủy"))return "Đã hủy";
            if(result.Contains("Tạm dừng"))return "Tạm dừng";
            if(result.Contains("Chưa xác định"))return "Chưa xác định";
            if(result.Contains("Lỗi") || result.Contains("bại") || result.Contains("từ chối"))return "Lỗi";
            return "Đang chạy";
        }
        private List<TripRow> FilteredTripRows()
        {
            string mode=FilterValue(tripModeFilter),result=FilterValue(tripResultFilter),query=tripSearch==null ? "" : tripSearch.Text.Trim();
            return TripRows(FilterValue(tripRobotFilter)).Where(r=>(mode==null || r.Mode==mode) && (result==null || ResultGroup(r.Result)==result)
                && (query.Length==0 || (r.Route??"").IndexOf(query,StringComparison.CurrentCultureIgnoreCase)>=0)).ToList();
        }
        // Chỉ ẩn INFO thao tác/nhiệm vụ thường quy. WARN/ERROR và dừng khẩn
        // vẫn được giữ; không xóa các dòng cũ khỏi kho nhật ký.
        private static bool RoutineEventInfo(string level,string message,string storedGroup=null)
        {
            if(!String.Equals(String.IsNullOrEmpty(level) ? "INFO":level,"INFO",StringComparison.OrdinalIgnoreCase))return false;
            string text=(message??"").ToLowerInvariant();
            if(text.Contains("khẩn cấp")||text.Contains("dừng toàn đội"))return false;
            if(text.Contains("phiên bridge:"))return true;
            string category=LegacyEventCategory(message);
            return category=="Điều hướng"||category=="Điều khiển tay"||category=="Nhiệm vụ"||
                storedGroup=="Điều hướng"||storedGroup=="Điều khiển tay"||storedGroup=="Nhiệm vụ";
        }
        private List<ReportEvent> FilteredEvents()
        {
            string robot=FilterValue(eventRobotFilter),level=FilterValue(eventLevelFilter),group=FilterValue(eventGroupFilter),query=eventSearch==null ? "" : eventSearch.Text.Trim();
            return reportEvents.OrderByDescending(e=>e.UtcTime).ThenByDescending(e=>e.Id,StringComparer.Ordinal).Where(e=>!RoutineEventInfo(e.Level,e.Message,e.Group) && (eventSessionFilter==null || eventSessionFilter.SelectedIndex!=1 || e.SessionId==eventSessionId) && (robot==null || e.Robot==robot) && (level==null || LevelText(e.Level)==level) && (group==null || EventDisplayGroup(e)==group)
                && (query.Length==0 || (e.Message??"").IndexOf(query,StringComparison.CurrentCultureIgnoreCase)>=0)).ToList();
        }
        private void RefreshHistoryEvents()
        {
            if(eventListView==null || eventCountsLabel==null)return;
            if(mainTabs.SelectedTab!=historyTab || historySections.SelectedIndex!=2){reportEventsDirty=true;return;}
            SyncHistoryRobots();var all=FilteredEvents();eventPage=Math.Min(eventPage,Math.Max(0,(all.Count-1)/EventsPerPage));
            int first=eventPage*EventsPerPage;var shown=all.Skip(first).Take(EventsPerPage).ToArray();int i=first;
            eventListView.BeginUpdate();eventListView.Items.Clear();
            foreach(var entry in shown)
            {
                var row=new ListViewItem(new[]{(++i).ToString(),entry.Time.ToString("dd/MM/yyyy HH:mm:ss"),entry.Robot,LevelText(entry.Level),EventDisplayGroup(entry),entry.Message});
                row.ToolTipText=entry.Message;row.ForeColor=entry.Level=="ERROR" || entry.Level=="TIMEOUT" ? Color.Firebrick : entry.Level=="WARN" ? WarningColor : ForeColor;eventListView.Items.Add(row);
            }
            eventListView.EndUpdate();reportEventsDirty=false;
            eventCountsLabel.Text=String.Format("Sự kiện toàn đội · {0} cảnh báo · {1} lỗi · {2} thông tin · Hiển thị {3}/{4}",all.Count(e=>LevelText(e.Level)=="Cảnh báo"),all.Count(e=>LevelText(e.Level)=="Lỗi"),all.Count(e=>LevelText(e.Level)=="Thông tin"),shown.Length,all.Count)+String.Format(" · Trang {0}/{1}",eventPage+1,Math.Max(1,(all.Count+EventsPerPage-1)/EventsPerPage));
            newerEventsButton.Enabled=eventPage>0;olderEventsButton.Enabled=first+shown.Length<all.Count;RenderEventStorageStatus();
        }
        private static string LegacyEventCategory(string message)
        {
            string text=(message??"").ToLowerInvariant();
            if(text.Contains("wait"))return "WAIT";
            if(Regex.IsMatch(text,@"\bpin\b") || text.Contains("sạc"))return "Pin";
            if(text.Contains("điều khiển tay") || text.Contains("thủ công") || text.Contains("tiếp quản"))return "Điều khiển tay";
            if(text.Contains("phục hồi") || text.Contains("lùi"))return "Phục hồi";
            if(text.Contains("giao thông") || text.Contains("nhường") || text.Contains("điều phối"))return "Giao thông";
            if(text.Contains("nav2") || text.Contains("điều hướng") || text.Contains("goal") || text.Contains("tiến triển") || text.Contains("lập đường"))return "Điều hướng";
            if(text.Contains("kết nối") || text.Contains("udp"))return "Kết nối";
            if(text.Contains("dữ liệu") || text.Contains("clock") || text.Contains("vị trí") || text.Contains("vận tốc") || text.Contains("thời gian mô phỏng"))return "Nguồn dữ liệu";
            if(text.Contains("chuyến") || text.Contains("hàng") || text.Contains("nhiệm vụ") || text.Contains("nhà máy") || text.Contains("phân công") || text.Contains("vai trò") || text.Contains("tác vụ"))return "Nhiệm vụ";
            return "Hệ thống";
        }
        // Chuyển nhóm cũ khi xem/lọc/xuất, giữ nguyên dữ liệu gốc trong JSONL.
        private static string EventDisplayGroup(ReportEvent entry)
        {
            string text=(entry.Message??"").ToLowerInvariant();
            if(text.Contains("tiến triển vị trí")||text.Contains("kiểm tra kẹt")||text.Contains("chờ lập đường"))return "Giao thông & phục hồi";
            switch(entry.Group){
                case "Giao thông & phục hồi":case "Pin & sạc":case "Kết nối & dữ liệu":return entry.Group;
                case "WAIT":case "Giao thông":case "Phục hồi":return "Giao thông & phục hồi";
                case "Pin":return "Pin & sạc";
                case "Kết nối":case "Nguồn dữ liệu":return "Kết nối & dữ liệu";
                default:return EventGroup(entry.Message);
            }
        }
        private static string EventGroup(string message)
        {
            // Ưu tiên nguyên nhân kỹ thuật, kể cả khi câu chứa từ thủ công/nhiệm vụ.
            string text=(message??"").ToLowerInvariant();
            if(text.Contains("khẩn cấp")||text.Contains("dừng toàn đội"))return "Hệ thống";
            if(Regex.IsMatch(text,@"\bpin\b")||text.Contains("sạc"))return "Pin & sạc";
            if(text.Contains("wait")||text.Contains("giao thông")||text.Contains("nhường")||text.Contains("điều phối")||text.Contains("phục hồi")||text.Contains("lùi")||text.Contains("kẹt")||text.Contains("tiến triển")||text.Contains("chờ lập đường"))return "Giao thông & phục hồi";
            if(text.Contains("kết nối")||text.Contains("udp")||text.Contains("dữ liệu")||text.Contains("clock")||text.Contains("pose")||text.Contains("odom")||text.Contains("vị trí")||text.Contains("vận tốc")||text.Contains("thời gian mô phỏng"))return "Kết nối & dữ liệu";
            return "Hệ thống";
        }
        private void RefreshHistoryIfNeeded()
        {
            if(mainTabs.SelectedTab!=historyTab)return;
            if(historySections.SelectedIndex==0 && historyTripsDirty)RefreshTrips();
            if(historySections.SelectedIndex==2 && reportEventsDirty)RefreshHistoryEvents();
        }
        #endregion

        #region Khối B · Lập bảng và xuất báo cáo Excel theo dữ liệu đang chọn
        private Button exportEventsButton;
        private AutomaticTripHistory automaticHistory;
        private bool reportExportBusy;
        private Task reportExportTask=Task.CompletedTask;
        private readonly List<ReportEvent> reportEvents=new List<ReportEvent>();
        private readonly Dictionary<string,string> reportObservations=new Dictionary<string,string>();
        private EventHistoryStore eventHistory;
        private readonly string eventSessionId=Guid.NewGuid().ToString("N");
        private sealed class TripRow {public string Robot,Mode,Route,Result;public DateTime Sort;public object Start,End,Duration;}
        private void InitializeReports()
        {
            // Các sự kiện lúc dựng map xuất hiện trước khi biết đường dẫn lưu: ghi bù đúng một lần.
            eventHistory=new EventHistoryStore(operatorStore.DirectoryPath,eventSessionId);eventHistory.Error+=EventHistoryError;
            var startup=reportEvents.ToArray();reportEvents.Clear();reportEvents.AddRange(eventHistory.ReadAll());
            var known=new HashSet<string>(reportEvents.Select(r=>r.Id));
            foreach(var entry in startup)if(known.Add(entry.Id)){reportEvents.Add(entry);eventHistory.Append(entry);}
            RenderEventStorageStatus();
            automaticHistory=new AutomaticTripHistory(operatorStore.DirectoryPath);
            automaticHistory.Error+=ReportStoreError;
            if(automaticHistory.Warning!=null)AddEvent("WARN",automaticHistory.Warning);
            RefreshTrips();
        }
        private void ReportStoreError(string message){OnUi(()=>AddEvent("ERROR",message));}
        private void RenderEventStorageStatus()
        {
            if(eventStorageLabel==null)return;string warning=eventHistory==null ? null : eventHistory.Warning;
            eventStorageLabel.Text=String.IsNullOrEmpty(warning) ? "Lưu tự động qua các phiên · Không tự xóa nhật ký · 500 dòng/trang" : warning;
            eventStorageLabel.ForeColor=String.IsNullOrEmpty(warning) ? Color.SlateGray : Color.Firebrick;
            if(eventHistory!=null)hints.SetToolTip(eventStorageLabel,String.IsNullOrEmpty(warning) ? eventHistory.DirectoryPath : warning);
        }
        private void EventHistoryError(string message)
        {
            // Lỗi cũng vào hàng đợi; backoff và thông báo chỉ khi lỗi đổi ngăn vòng lặp tự ghi lỗi.
            OnUi(()=>{RecordReportEvent("ERROR",message);RenderEventStorageStatus();});
        }
        private BrightReportList ReportList(string name,string[] columns,int wide)
        {
            var list=new BrightReportList{Name=name};foreach(string c in columns)list.Columns.Add(c,120,HorizontalAlignment.Center);
            list.SizeChanged+=(s,e)=>list.FitColumns(wide);return list;
        }
        private Button ExcelButton(string text,string name,int width)
        {
            var button=MakeButton(text,name,width);button.BackColor=Color.FromArgb(228,242,235);button.ForeColor=Color.FromArgb(22,97,61);
            button.Image=UiIcons.CreateButtonImage("excel",button.ForeColor);button.TextImageRelation=TextImageRelation.ImageBeforeText;
            button.Disposed+=(s,e)=>button.Image.Dispose();return button;
        }
        private void ObserveAutomaticHistory(FactorySnapshot state,IEnumerable<WarehouseEvent> events)
        {
            if(automaticHistory==null || state==null)return;
            var before=automaticHistory.GetTrips(null).ToDictionary(r=>r.Session+":"+r.Robot+":"+r.Task,r=>r.State);
            if(automaticHistory.Observe(state.SessionId,state.Robots,events))
            {
                RefreshTrips();
                foreach(var trip in automaticHistory.GetTrips(null))
                {
                    string previous,key=trip.Session+":"+trip.Robot+":"+trip.Task;
                    if(before.TryGetValue(key,out previous) && previous==trip.State)continue;
                    string route=(trip.Source??"OUT")+" → "+(trip.Destination??"IN");
                    AddEvent(trip.State=="fault" || trip.State=="unknown" ? "WARN" : "INFO",trip.Robot+" · "+
                        (trip.State=="succeeded" ? "Đã ghi nhận hoàn thành giao hàng " : trip.State=="paused" ? "Tạm dừng chuyến Auto " : trip.State=="fault" ? "Chuyến Auto cần xử lý " : trip.State=="unknown" ? "Chưa xác định kết quả chuyến " : "Đang theo dõi chuyến Auto ")+route);
                }
            }
        }
        private List<TripRow> TripRows(string robot)
        {
            var rows=new List<TripRow>();
            if(operatorStore!=null)foreach(var t in operatorStore.GetTrips(robot))rows.Add(new TripRow{
                Robot=t.RobotId,Mode="Thủ công",Route=t.Label??(t.X.HasValue && t.Y.HasValue ? String.Format("({0:0.00}; {1:0.00}) m",t.X,t.Y) : "Đích tùy chọn"),
                Start=t.StartedUtc.ToLocalTime(),End=t.EndedUtc.HasValue ? (object)t.EndedUtc.Value.ToLocalTime() : null,
                Duration=t.EndedUtc.HasValue ? (object)Math.Max(0,(t.EndedUtc.Value-t.StartedUtc).TotalSeconds) : null,
                Sort=t.StartedUtc,Result=NavigationText(t.State)});
            if(automaticHistory!=null)foreach(var t in automaticHistory.GetTrips(robot))
            {
                bool real=t.StartedUtc.HasValue || !t.StartedSim.HasValue && t.EndedUtc.HasValue;
                object start=real ? (t.StartedUtc.HasValue ? (object)t.StartedUtc.Value.ToLocalTime() : null) : t.StartedSim.HasValue ? new SimulationSeconds(t.StartedSim.Value) : null;
                object end=real ? (t.EndedUtc.HasValue ? (object)t.EndedUtc.Value.ToLocalTime() : null) : t.EndedSim.HasValue ? new SimulationSeconds(t.EndedSim.Value) : null;
                double? duration=real ? t.RealElapsedSeconds ?? (t.StartedUtc.HasValue && t.EndedUtc>=t.StartedUtc ? (double?)(t.EndedUtc.Value-t.StartedUtc.Value).TotalSeconds : null) :
                    t.StartedSim.HasValue && t.EndedSim>=t.StartedSim ? (double?)(t.EndedSim.Value-t.StartedSim.Value) : null;
                rows.Add(new TripRow{Robot=t.Robot,Mode="Auto",Route=(t.Source??"Chưa ghi nhận OUT")+" → "+(t.Destination??"Chưa ghi nhận IN"),
                    Start=start,End=end,Duration=duration.HasValue ? (object)duration.Value : null,Sort=t.StartedUtc??t.ObservedUtc,
                    Result=t.State=="succeeded" ? "Hoàn thành" : t.State=="paused" ? "Tạm dừng" : t.State=="fault" ? "Lỗi · chờ xử lý" : t.State=="unknown" ? "Chưa xác định" : "Đang chạy"});
            }
            return rows.OrderByDescending(r=>r.Sort).ToList();
        }
        private static string TimeText(object value)
        {
            if(value==null)return "—";
            if(value is DateTime)return ((DateTime)value).ToString("dd/MM/yyyy HH:mm:ss");
            if(value is SimulationSeconds)return ((SimulationSeconds)value).Value.ToString("0.0")+" s MP";
            return value.ToString();
        }
        private ReportSheet TripSheet()
        {
            var s=new ReportSheet{Name="Lịch sử chuyến",Title="LỊCH SỬ CHUYẾN ĐỘI ROBOT",Scope=(FilterValue(tripRobotFilter)??"Toàn đội")+" · Chế độ: "+(FilterValue(tripModeFilter)??"Tất cả")+" · Kết quả: "+(FilterValue(tripResultFilter)??"Tất cả")+" · Tìm: "+(tripSearch==null ? "" : tripSearch.Text),
                Headers=new[]{"STT","Robot","Chế độ","Hành trình / đích","Bắt đầu","Kết thúc","Thời lượng","Kết quả"},DurationColumns=new[]{6},Widths=new double[]{8,16,16,36,25,25,20,28}};
            s.Notes.Add("Thời lượng thực hiển thị phút:giây. ROS ghi UTC; mốc thời gian hiển thị giờ địa phương. Chuyến cũ s MP giữ đơn vị giây mô phỏng; mốc thiếu để trống.");
            s.Notes.Add("Thời lượng thực tính cả lúc mô phỏng dừng hoặc chạy chậm; không lấy giờ nhận UDP để suy ra thời gian nhiệm vụ.");
            int i=0;foreach(var r in FilteredTripRows()){
                // Chuyến cũ chỉ có clock mô phỏng không được hiển thị như thời lượng thực.
                object duration=r.Duration;
                if((r.Start is SimulationSeconds || r.End is SimulationSeconds) && duration is double)duration=new SimulationSeconds((double)duration);
                s.Rows.Add(new object[]{++i,r.Robot,r.Mode,r.Route,r.Start,r.End,duration,r.Result});
            }
            return s;
        }
        private ReportSheet EventsSheet()
        {
            var s=new ReportSheet{Name="Sự kiện và cảnh báo",Title="SỰ KIỆN VÀ CẢNH BÁO TOÀN ĐỘI",Scope=(FilterValue(eventRobotFilter)??"Toàn đội")+" · Mức độ: "+(FilterValue(eventLevelFilter)??"Tất cả")+" · Nhóm: "+(FilterValue(eventGroupFilter)??"Tất cả")+" · Tìm: "+(eventSearch==null ? "" : eventSearch.Text)+" · "+(eventSessionFilter!=null && eventSessionFilter.SelectedIndex==1 ? "Phiên SCADA hiện tại" : "Tất cả các phiên đã lưu"),Headers=new[]{"STT","Thời gian","Robot","Mức độ","Nhóm","Nội dung"},Widths=new double[]{8,26,18,18,30,95}};
            int i=0;foreach(var e in FilteredEvents())s.Rows.Add(new object[]{++i,e.Time,e.Robot,LevelText(e.Level),EventDisplayGroup(e),e.Message});return s;
        }
        private static string LevelText(string level){return level=="ERROR" || level=="TIMEOUT" ? "Lỗi" : level=="WARN" ? "Cảnh báo" : "Thông tin";}
        private void RecordReportEvent(string level,string message)
        {
            if(RoutineEventInfo(level,message))return;
            var match=Regex.Match(message??"",@"\brobot_\d+\b");
            var entry=new ReportEvent{Id=Guid.NewGuid().ToString("N"),SessionId=eventSessionId,RosSessionId=factorySession,Time=DateTime.Now,Robot=match.Success ? match.Value : "Toàn đội",Level=String.IsNullOrEmpty(level) ? "INFO" : level,Message=message??"",Group=EventGroup(message)};
            reportEvents.Add(entry);
            if(eventHistory!=null)eventHistory.Append(entry);
            reportEventsDirty=true;
        }
        private void ObserveReport(string key,string state,string robot,string message,string level)
        {
            string previous;if(reportObservations.TryGetValue(key,out previous) && previous==state)return;
            reportObservations[key]=state;AddEvent(level,robot+" · "+message);
        }
        private readonly RobotAlertTracker robotAlerts=new RobotAlertTracker();
        private void ObserveFleetReportEvents()
        {
            if(fleetClient==null || !fleetClient.IsRunning)return;
            double now=Stopwatch.GetTimestamp()/(double)Stopwatch.Frequency;
            foreach(var connection in fleetClient.Connections)
            {
                var sample=connection.Telemetry.Telemetry;
                var control=connection.Control;
                foreach(var entry in robotAlerts.Observe(connection.RobotId,sample.Packet,sample.IsFresh,
                    control==null ? null : control.Snapshot,control==null ? null : control.OperatorState,now))
                    AddEvent(entry.Level,entry.Message);
            }
        }
        private async Task ExportReport(string filename,params ReportSheet[] sheets)
        {
            if(reportExportBusy)return;
            using(var dialog=new SaveFileDialog{Title="Xuất báo cáo Excel",Filter="Excel Workbook (*.xlsx)|*.xlsx",DefaultExt="xlsx",AddExtension=true,FileName=filename+"_"+DateTime.Now.ToString("yyyyMMdd_HHmmss")+".xlsx",OverwritePrompt=true})
            {
                if(dialog.ShowDialog(this)!=DialogResult.OK)return;
                reportExportBusy=true;exportTripsButton.Enabled=exportEventsButton.Enabled=false;
                try
                {
                    var stamp=DateTimeOffset.Now;string path=dialog.FileName;reportExportTask=Task.Run(()=>ExcelReportWriter.Write(path,stamp,sheets));
                    await reportExportTask;if(!closing)AddEvent("INFO","Đã xuất báo cáo Excel: "+dialog.FileName);
                }
                catch(Exception e){if(!closing){AddEvent("ERROR","Không xuất được Excel: "+e.Message);MessageBox.Show(this,e.Message,"Xuất báo cáo Excel",MessageBoxButtons.OK,MessageBoxIcon.Warning);}}
                finally{reportExportBusy=false;if(!closing)exportTripsButton.Enabled=exportEventsButton.Enabled=true;}
            }
        }
        private ReportSheet[] ProductionSheets()
        {
            var s=factorySnapshot;bool fresh=FactoryFresh && fleetClient!=null && fleetClient.IsRunning;
            var sheet=new ReportSheet{Name="Tổng hợp",Title="BÁO CÁO SẢN XUẤT NHÀ MÁY",Scope="Nhà máy nhiều công đoạn · Đơn vị: kiện · "+(fresh ? "Dữ liệu mới" : s==null ? "Chưa có dữ liệu" : "Dữ liệu đã cũ"),Headers=new[]{"Công đoạn","Chờ IN","Trên máy","Chờ OUT","Đã hoàn tất","Trạng thái"},Widths=new double[]{38,16,16,16,20,32}};
            sheet.Summary=s==null ? "Chưa có số lượng được ROS xác nhận." : String.Format("Đã nhập: {0} · Trên máy: {1} · Đã xuất: {2} · Còn trong hệ thống: {3}",s.Totals[0],s.Stations.Count(b=>b.ProcessState>0),s.Totals[1],s.Totals[2]);
            sheet.Notes.Add(s==null ? "" : String.Format("Chờ IN: {0} · Chờ OUT: {1} · Trên robot: {2}",s.Stations.Sum(b=>b.Input),s.Stations.Sum(b=>b.Output),s.Cargo.Count(n=>n>0)));
            sheet.Notes.Add("Đã hoàn tất là lũy kế từng công đoạn; không cộng các công đoạn để tính hàng đã xuất.");
            if(s!=null)for(int i=0;i<s.Stations.Length;i++){var b=s.Stations[i];sheet.Rows.Add(new object[]{(i+1).ToString("00")+". "+FactoryRoles.StationNames[i],b.Input,b.ProcessState>0 ? 1 : 0,b.Output,i==0 ? null : (object)b.Completed,ProductionState(i,b)});}
            var log=new ReportSheet{Name="Nhật ký sản xuất",Title="NHẬT KÝ SẢN XUẤT",Scope="Phiên sản xuất hiện tại · Nhật ký ROS đang lưu trên SCADA (tối đa 1.000 sự kiện)",Headers=new[]{"STT","Thời gian mô phỏng (s)","Sự kiện","Robot","Vị trí","Thay đổi","Số lượng sau"},Widths=new double[]{8,26,32,18,20,18,20}};
            int index=0;foreach(var e in factoryLog)log.Rows.Add(new object[]{++index,e.SimulationTime,FactoryEvent(e.Kind),String.IsNullOrEmpty(e.RobotId)?"—":e.RobotId,e.Location,e.Delta,e.Quantity});return new[]{sheet,log};
        }
        private static string ProductionState(int i,FactoryStation b){return i==0 ? "Cấp nguyên liệu" : b.ProcessState==2 ? "Chờ chuyển ra OUT" : b.ProcessState==1 ? "Đang gia công" : b.Output>0 ? "Chờ lấy hàng" : "Chờ hàng";}
        #endregion

    }

}
