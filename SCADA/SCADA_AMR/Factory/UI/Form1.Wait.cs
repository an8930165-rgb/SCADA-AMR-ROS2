// WAIT: số tổng hợp ở Thống kê; từng lượt ở Lịch sử; bộ đếm hiện tại ở Dữ liệu robot.
// Chỉ đọc phép đo ROS, không dùng timer UI để tự cộng thời gian.
using System;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.Linq;
using System.Threading.Tasks;
using System.Windows.Forms;
using SCADA_AMR.Controls;
using SCADA_AMR.Models;
using SCADA_AMR.Networking;
using SCADA_AMR.Services;
namespace SCADA_AMR
{
    public partial class Form1
    {
        private TabPage fleetWaitPage,waitHistoryPage;
        private ListView fleetWaitTable,waitListView;
        private Label[] waitFleetKpis;
        private Label waitHistoryCount,waitHistoryStatus,waitRangeArrow;
        private ComboBox waitRobotFilter,waitStatusFilter,waitPeriod,waitRoleFilter;
        private DateTimePicker waitFrom,waitTo;
        private Button waitOlder,waitNewer,waitExport;
        private WaitHistorySnapshot waitHistorySnapshot;
        private int waitPage;
        private long waitPollAt,waitRenderAt,waitGeneration;
        private bool waitPolling,waitBinding,waitExportBusy;
        private string waitHistoryKey;
        private void InitializeWaitViews()
        {
            var root=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=3,Padding=new Padding(2)};
            root.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));root.RowStyles.Add(new RowStyle(SizeType.Absolute,100));root.RowStyles.Add(new RowStyle(SizeType.Percent,100));root.RowStyles.Add(new RowStyle(SizeType.Absolute,36));fleetWaitPage.Controls.Add(root);
            var box=new Panel{Dock=DockStyle.Fill};root.Controls.Add(box,0,0);
            waitFleetKpis=BuildAnalyticsKpis(box,new[]{"Lượt đã kết thúc","Tổng WAIT đã kết thúc","WAIT trung bình","WAIT lâu nhất"},new[]{"robot","clock","clock","clock"});
            fleetWaitTable=ReportList("fleetWaitTable",new[]{"Robot","Số lượt kết thúc","Tổng WAIT (s)","Trung bình (s)","Lâu nhất (s)","Gián đoạn"},0);((BrightReportList)fleetWaitTable).ColumnWeights=new[]{.18,.17,.18,.17,.17,.13};root.Controls.Add(fleetWaitTable,0,1);
            var open=MakeButton("Xem các lượt WAIT","openWaitHistory",190);open.Click+=(s,e)=>OpenWaitHistoryFromAnalytics();root.Controls.Add(open,0,2);
            BuildWaitHistoryPage();RenderWaitViews();
        }
        private void BuildWaitHistoryPage()
        {
            waitHistoryPage=new TabPage("Lượt WAIT"){Name="waitHistoryPage",BackColor=Color.White};var eventsPage=historySections.TabPages[1];historySections.TabPages.Remove(eventsPage);historySections.TabPages.Add(waitHistoryPage);historySections.TabPages.Add(eventsPage);
            FlowLayoutPanel tools;var root=HistoryPage(waitHistoryPage,out tools,out waitHistoryCount);
            waitPeriod=HistoryFilter(tools,"Khoảng","waitPeriod",145,"Phiên hiện tại","Hôm nay","Khoảng thời gian");
            waitFrom=new DateTimePicker{Name="waitFrom",Width=155,Format=DateTimePickerFormat.Custom,CustomFormat="dd/MM/yyyy HH:mm",Value=DateTime.Today,Margin=new Padding(0,5,0,0),Enabled=false,Visible=false};
            waitRangeArrow=new Label{Name="waitRangeArrow",Text="→",AutoSize=true,Margin=new Padding(4,10,4,0),Visible=false};
            waitTo=new DateTimePicker{Name="waitTo",Width=155,Format=DateTimePickerFormat.Custom,CustomFormat="dd/MM/yyyy HH:mm",Value=DateTime.Now,Margin=new Padding(0,5,6,0),Enabled=false,Visible=false};
            tools.Controls.AddRange(new Control[]{waitFrom,waitRangeArrow,waitTo});
            waitRobotFilter=HistoryFilter(tools,"Robot","waitRobotFilter",125,"Toàn đội");waitStatusFilter=HistoryFilter(tools,"Trạng thái","waitStatusFilter",145,"Tất cả","Đang chờ","Đã kết thúc","Bị ngắt");
            waitRoleFilter=HistoryFilter(tools,"Vai trò","waitRoleFilter",185,new[]{"Tất cả vai trò"}.Concat(FactoryRoles.Codes.Select(FactoryRoles.Name)).ToArray());
            waitExport=ExcelButton("Xuất lượt WAIT","waitExport",175);tools.Controls.Add(waitExport);waitExport.Click+=async(s,e)=>await ExportWaitReport();
            waitListView=ReportList("waitListView",new[]{"Robot","Chế độ","Bắt đầu","Kết thúc","Thời gian (s)","Kết quả"},5);
            ((BrightReportList)waitListView).ColumnWeights=new[]{.12,.10,.22,.22,.11,.23};root.Controls.Add(waitListView,0,2);
            var footer=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=3};footer.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));footer.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,100));footer.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,100));
            waitHistoryStatus=new Label{Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleLeft,ForeColor=Color.SlateGray,AutoEllipsis=true};waitNewer=MakeButton("Mới hơn","waitNewer",95);waitOlder=MakeButton("Cũ hơn","waitOlder",95);waitNewer.Dock=waitOlder.Dock=DockStyle.Fill;waitNewer.Margin=waitOlder.Margin=Padding.Empty;footer.Controls.Add(waitHistoryStatus,0,0);footer.Controls.Add(waitNewer,1,0);footer.Controls.Add(waitOlder,2,0);root.Controls.Add(footer,0,3);
            EventHandler changed=(s,e)=>{if(waitBinding)return;SetWaitRangeVisible(waitPeriod.SelectedIndex==2);waitPage=0;waitGeneration++;waitPollAt=0;waitHistorySnapshot=null;RenderWaitHistory();};
            foreach(var b in new[]{waitPeriod,waitRobotFilter,waitStatusFilter,waitRoleFilter})b.SelectedIndexChanged+=changed;waitFrom.ValueChanged+=changed;waitTo.ValueChanged+=changed;
            waitNewer.Click+=(s,e)=>{if(waitPage>0)waitPage--;waitGeneration++;waitPollAt=0;RenderWaitHistory();};waitOlder.Click+=(s,e)=>{waitPage++;waitGeneration++;waitPollAt=0;RenderWaitHistory();};historySections.SelectedIndexChanged+=(s,e)=>{waitGeneration++;waitPollAt=0;};
        }

        private bool WaitHistoryVisible {get{return mainTabs.SelectedTab==historyTab&&historySections.SelectedTab==waitHistoryPage;}}
        private string WaitScope {get{return waitPeriod.SelectedIndex==0 ? "session":"period";}}
        private DateTime WaitStart {get{return waitPeriod.SelectedIndex==0 ? DateTime.UtcNow.AddDays(-30):waitPeriod.SelectedIndex==1 ? DateTime.Today.ToUniversalTime():waitFrom.Value.ToUniversalTime();}}
        private DateTime WaitEnd {get{return waitPeriod.SelectedIndex==2 ? waitTo.Value.ToUniversalTime():DateTime.UtcNow;}}
        private string WaitStatusCode {get{return new[]{"all","active","completed","interrupted"}[waitStatusFilter.SelectedIndex];}}
        private string WaitRobotCode {get{return waitRobotFilter.SelectedIndex<=0 ? "all":waitRobotFilter.SelectedItem.ToString();}}
        private string WaitRoleCode {get{return waitRoleFilter.SelectedIndex<=0 ? "all":FactoryRoles.Codes[waitRoleFilter.SelectedIndex-1];}}
        private string WaitFilterKey {get{return waitPeriod.SelectedIndex+":"+(waitPeriod.SelectedIndex==2 ? waitFrom.Value.Ticks+":"+waitTo.Value.Ticks:"dynamic")+":"+WaitRobotCode+":"+WaitStatusCode+":"+WaitRoleCode+":"+waitPage;}}
        private void SetWaitRangeVisible(bool visible)
        {
            var parent=waitFrom.Parent;
            if(parent!=null)parent.SuspendLayout();
            try{
                waitFrom.Enabled=waitTo.Enabled=visible;
                waitFrom.Visible=visible;
                waitRangeArrow.Visible=visible;
                waitTo.Visible=visible;
                if(parent!=null){
                    int anchor=parent.Controls.GetChildIndex(waitPeriod);
                    parent.Controls.SetChildIndex(waitFrom,anchor+1);
                    parent.Controls.SetChildIndex(waitRangeArrow,anchor+2);
                    parent.Controls.SetChildIndex(waitTo,anchor+3);
                }
            }finally{if(parent!=null)parent.ResumeLayout(true);}
        }
        private void OpenWaitHistoryFromAnalytics()
        {
            waitBinding=true;try{
                waitPeriod.SelectedIndex=fleetAnalyticsFilters.Period.SelectedIndex;waitFrom.Value=fleetAnalyticsFilters.From.Value;waitTo.Value=fleetAnalyticsFilters.To.Value;
                SetWaitRangeVisible(waitPeriod.SelectedIndex==2);
                string robot=AnalyticsRobotCode;if(robot!="all"&&!waitRobotFilter.Items.Contains(robot))waitRobotFilter.Items.Add(robot);
                waitRobotFilter.SelectedIndex=robot=="all" ? 0:waitRobotFilter.Items.IndexOf(robot);waitStatusFilter.SelectedIndex=0;waitRoleFilter.SelectedIndex=fleetAnalyticsFilters.Role.SelectedIndex;
            }finally{waitBinding=false;}
            waitPage=0;waitGeneration++;waitPollAt=0;waitHistorySnapshot=null;mainTabs.SelectedTab=historyTab;historySections.SelectedTab=waitHistoryPage;RenderWaitHistory();
        }
        private void TickWaitViews()
        {
            if(waitHistoryPage==null||closing)return;
            if(waitRenderAt==0||Elapsed(waitRenderAt)>=1000){waitRenderAt=Stopwatch.GetTimestamp();if(mainTabs.SelectedTab==analyticsTab&&analyticsSnapshot!=null&&!AnalyticsAvailable){analyticsSnapshot=null;RenderAnalytics();}if(mainTabs.SelectedTab==dataTab)RenderCurrentWait();}
            if(!WaitHistoryVisible||waitPolling||waitExportBusy||!fleetClient.IsRunning||!IsFactoryLayout||waitPollAt!=0&&Elapsed(waitPollAt)<5000)return;
            var c=fleetClient.GetRobot("robot_1").Control;if(!c.Snapshot.IsFresh||!c.Snapshot.LayoutMatches)return;
            waitPollAt=Stopwatch.GetTimestamp();_ = PollWaitHistory(c);
        }
        private async Task PollWaitHistory(UdpControlClient client)
        {
            waitPolling=true;long generation=waitGeneration,session=client.Snapshot.SessionId;string key=WaitFilterKey;
            try{
                var data=await client.GetWaitHistoryAsync(WaitScope,WaitStart,WaitEnd,WaitRobotCode,WaitStatusCode,waitPage,false,WaitRoleCode);
                if(closing||!fleetClient.IsRunning||client.Snapshot.SessionId!=session||generation!=waitGeneration||key!=WaitFilterKey)return;
                waitHistorySnapshot=data;waitHistoryKey=key;RenderWaitHistory();
            }catch(Exception e){if(!closing&&generation==waitGeneration){waitHistoryStatus.Text="Chưa tải được lịch sử WAIT: "+e.Message;if(waitPage>0){waitPage=0;waitPollAt=0;}}}
            finally{waitPolling=false;}
        }
        private double? LiveWait(string robot,bool live=true)
        {
            if(!live||fleetClient==null||!fleetClient.IsRunning)return null;
            var c=fleetClient.Connections.FirstOrDefault(r=>r.RobotId==robot);var s=c==null ? null:c.Control.Snapshot;var t=s==null ? null:s.Traffic;
            if(s==null||!s.IsFresh||t==null||!t.IsFresh||!t.SourceFresh||t.WaitMode==null||t.WaitMode=="UNKNOWN")return null;
            return t.WaitMode=="WAIT"&&t.WaitId!=null ? t.WaitMilliseconds/1000.0:0.0;
        }
        private static string WaitSeconds(double? n){return n.HasValue ? n.Value.ToString("0.00",CultureInfo.CurrentCulture)+" s":"—";}
        // Kết quả có ưu tiên trạng thái thật; mã chưa biết không được gọi là mất dữ liệu.
        private static string WaitResult(WaitRecord record)
        {
            if(record.Status=="active")return "Đang chờ giao thông";
            if(record.Status=="completed"){
                switch(record.Reason){
                    case "released":case "RUN":case "SLOW":return "Được phép đi tiếp";
                    case "moved":return "Đã di chuyển trở lại";
                    default:return "Đã kết thúc lượt chờ";
                }
            }
            switch(record.Reason){
                case "canceled":case "operator_stopped":case "manual_stop":return "Đã hủy/dừng điều hướng";
                case "goal_changed":return "Đã đổi đích";
                case "source_lost":case "source_changed":case "session_changed":case "monitor_restarted":case "missing_transition":return "Gián đoạn dữ liệu";
                case "recovery_started":return "Chuyển sang phục hồi";
                case "navigation_fault":return "Dừng do lỗi điều hướng";
                default:return "Lượt chờ bị ngắt";
            }
        }
        private void RenderWaitViews()
        {
            if(waitFleetKpis==null)return;var rows=AnalyticsRows;bool available=AnalyticsAvailable&&rows.Length>0&&rows.All(r=>r.WaitAvailable);
            long count=rows.Where(r=>r.WaitAvailable).Sum(r=>r.WaitCount);double total=rows.Where(r=>r.WaitAvailable).Sum(r=>r.WaitTotal);
            waitFleetKpis[0].Text=available ? count.ToString():"—";waitFleetKpis[1].Text=available ? WaitSeconds(total):"—";
            waitFleetKpis[2].Text=WaitSeconds(available&&count>0 ? (double?)total/count:null);waitFleetKpis[3].Text=WaitSeconds(available&&count>0 ? (double?)rows.Max(r=>r.WaitMaximum):null);
            fleetWaitTable.BeginUpdate();fleetWaitTable.Items.Clear();foreach(var r in rows)fleetWaitTable.Items.Add(new ListViewItem(new[]{r.RobotId,r.WaitAvailable ? r.WaitCount.ToString():"—",r.WaitAvailable ? r.WaitTotal.ToString("0.00"):"—",r.WaitMean.HasValue ? r.WaitMean.Value.ToString("0.00"):"—",r.WaitAvailable&&r.WaitCount>0 ? r.WaitMaximum.ToString("0.00"):"—",r.WaitAvailable ? r.WaitInterrupted.ToString():"—"}));fleetWaitTable.EndUpdate();
        }
        private void RenderWaitHistory()
        {
            if(waitListView==null)return;waitBinding=true;
            try{foreach(var r in fleetClient.Catalog)if(!waitRobotFilter.Items.Contains(r.Id))waitRobotFilter.Items.Add(r.Id);if(waitHistorySnapshot!=null)foreach(var r in waitHistorySnapshot.Rows)if(!waitRobotFilter.Items.Contains(r.RobotId))waitRobotFilter.Items.Add(r.RobotId);}finally{waitBinding=false;}
            if(!WaitHistoryVisible)return;var data=waitHistorySnapshot!=null&&waitHistoryKey==WaitFilterKey ? waitHistorySnapshot:null;
            waitListView.BeginUpdate();waitListView.Items.Clear();if(data!=null)for(int i=0;i<data.Rows.Length;i++){
                var r=data.Rows[i];var item=new ListViewItem(new[]{r.RobotId,r.Mode=="auto" ? "Auto":"Thủ công",r.StartUtc.ToLocalTime().ToString("dd/MM/yyyy HH:mm:ss.fff"),r.EndUtc.HasValue ? r.EndUtc.Value.ToLocalTime().ToString("dd/MM/yyyy HH:mm:ss.fff"):"—",r.Seconds.ToString("0.00"),WaitResult(r)});item.ForeColor=r.Status=="active" ? WarningColor:r.Status=="interrupted" ? Color.Firebrick:ForeColor;waitListView.Items.Add(item);
            }waitListView.EndUpdate();waitHistoryCount.Text=data==null ? "Đang chờ lịch sử WAIT từ ROS…":String.Format("{0} lượt phù hợp · Hiển thị {1}–{2} · Thời gian thực · Thủ công và Auto",data.Total,data.Total==0 ? 0:data.Offset+1,data.Offset+data.Rows.Length);waitNewer.Enabled=waitPage>0;waitOlder.Enabled=data!=null&&data.Offset+data.Rows.Length<data.Total;waitExport.Enabled=data!=null&&!waitExportBusy;waitHistoryStatus.Text=data==null ? "Chưa có dữ liệu":String.Format("Trang {0} · Cập nhật {1:HH:mm:ss} · Lượt gián đoạn được lưu riêng",waitPage+1,data.GeneratedUtc.ToLocalTime());
        }
        private void ResetWaitViews()
        {waitGeneration++;waitHistorySnapshot=null;waitHistoryKey=null;waitPollAt=0;waitPage=0;if(waitListView!=null){waitListView.Items.Clear();waitHistoryCount.Text="Chưa kết nối ROS";waitHistoryStatus.Text="";waitExport.Enabled=waitOlder.Enabled=waitNewer.Enabled=false;}RenderCurrentWait();RenderWaitViews();}
        // Lịch sử xuất từng lượt; bảng thống kê xuất ở trang Thống kê → WAIT.
        private async Task ExportWaitReport()
        {
            if(waitExportBusy||reportExportBusy||!fleetClient.IsRunning)return;waitExportBusy=true;long generation=waitGeneration;string key=WaitFilterKey;var client=fleetClient.GetRobot("robot_1").Control;long session=client.Snapshot.SessionId;
            try{
                var data=await client.GetWaitHistoryAsync(WaitScope,WaitStart,WaitEnd,WaitRobotCode,WaitStatusCode,0,true,WaitRoleCode);
                if(closing||!fleetClient.IsRunning||generation!=waitGeneration||key!=WaitFilterKey||client.Snapshot.SessionId!=session)return;
                await ExportReport("Lich_su_WAIT",WaitSheets(data));
            }catch(Exception e){if(!closing)AddEvent("WARN","Không xuất được lịch sử WAIT: "+e.Message);}finally{waitExportBusy=false;RenderWaitHistory();}
        }
        private ReportSheet[] WaitSheets(WaitHistorySnapshot data)
        {
            string scope=String.Format("{0:dd/MM/yyyy HH:mm:ss} → {1:dd/MM/yyyy HH:mm:ss} · {2} · {3} · {4}",data.FromUtc.ToLocalTime(),data.ToUtc.ToLocalTime(),waitRobotFilter.Text,waitStatusFilter.Text,waitRoleFilter.Text);
            var detail=new ReportSheet{Name="Luot WAIT",Title="LỊCH SỬ TỪNG LƯỢT WAIT",Scope=scope,Headers=new[]{"Robot","Chế độ","Bắt đầu","Kết thúc","Thời gian (s)","Kết quả"},Widths=new double[]{16,16,28,28,20,46}};
            detail.Notes.Add("Chỉ đo dừng nhường xe khác, odom đứng yên được xác nhận 0,3 giây; tính từ mẫu dừng đầu tiên. Thời lượng lấy phần giao với khoảng chọn. Bản ghi kiểu cũ không gộp vào phép đo này.");
            foreach(var r in data.Rows)detail.Rows.Add(new object[]{r.RobotId,r.Mode=="auto" ? "Auto":"Thủ công",r.StartUtc.ToLocalTime().ToString("dd/MM/yyyy HH:mm:ss.fff"),r.EndUtc.HasValue ? r.EndUtc.Value.ToLocalTime().ToString("dd/MM/yyyy HH:mm:ss.fff"):"—",r.Seconds,WaitResult(r)});
            return new[]{detail};
        }
    }
}
