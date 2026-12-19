// Thống kê chỉ ở một nơi: bộ lọc chung → báo cáo ROS → ba nhóm nội dung.
// Chọn robot để xem số liệu không thay đổi robot đang được điều khiển.
using System;
using System.Collections.Generic;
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
        private TabPage analyticsTab,fleetEffectivenessPage,fleetTimePage;
        private TabControl fleetAnalyticsSections;
        private Label[] fleetKpis;
        private Label analyticsStatus,analyticsResultLabel,analyticsInterventionLabel;
        private AnalyticsChart fleetCountChart,fleetStateChart,robotDistanceChart;
        private ListView analyticsTable,analyticsTimeTable;
        private Button fleetAnalyticsExport;
        private AnalyticsSnapshot analyticsSnapshot;
        private AnalyticsFilters fleetAnalyticsFilters;
        private long analyticsPollAt,analyticsGeneration,analyticsReceivedAt;
        private bool analyticsPolling,analyticsBinding;
        private string analyticsKey;
        private sealed class AnalyticsFilters
        {
            internal ComboBox Period,Role,Robot;
            internal DateTimePicker From,To;
            internal string RobotCode {get{return Robot.SelectedIndex<=0 ? "all":Robot.SelectedItem.ToString();}}
            internal string Key {get{return Period.SelectedIndex+":"+(Period.SelectedIndex==2 ? From.Value.Ticks+":"+To.Value.Ticks:"dynamic")+":"+Role.SelectedIndex+":"+RobotCode;}}
            internal string Scope {get{return Period.SelectedIndex==0 ? "session":"period";}}
            internal string RoleCode {get{return Role.SelectedIndex<=0 ? "all":FactoryRoles.Codes[Role.SelectedIndex-1];}}
            internal DateTime Start {get{return Period.SelectedIndex==0 ? DateTime.UtcNow.AddDays(-30):Period.SelectedIndex==1 ? DateTime.Today.ToUniversalTime():From.Value.ToUniversalTime();}}
            internal DateTime End {get{return Period.SelectedIndex==2 ? To.Value.ToUniversalTime():DateTime.UtcNow;}}
        }
        private string AnalyticsRobotCode {get{return fleetAnalyticsFilters==null ? "all":fleetAnalyticsFilters.RobotCode;}}
        private void BuildAnalyticsFilters(Control root)
        {
            var bar=new FlowLayoutPanel{Dock=DockStyle.Fill,WrapContents=false,AutoScroll=true,Padding=new Padding(0,5,0,0)};root.Controls.Add(bar);
            var f=fleetAnalyticsFilters=new AnalyticsFilters();
            f.Period=new ComboBox{Name="fleetAnalyticsPeriod",Width=142,DropDownStyle=ComboBoxStyle.DropDownList};
            f.Period.Items.AddRange(new object[]{"Phiên hiện tại","Hôm nay","Khoảng thời gian"});f.Period.SelectedIndex=0;
            f.From=new DateTimePicker{Width=153,Format=DateTimePickerFormat.Custom,CustomFormat="dd/MM/yyyy HH:mm",Value=DateTime.Today,Enabled=false};
            f.To=new DateTimePicker{Width=153,Format=DateTimePickerFormat.Custom,CustomFormat="dd/MM/yyyy HH:mm",Value=DateTime.Now,Enabled=false};
            f.Robot=new ComboBox{Name="analyticsRobotFilter",Width=125,DropDownStyle=ComboBoxStyle.DropDownList};f.Robot.Items.Add("Toàn đội");f.Robot.SelectedIndex=0;
            f.Role=new ComboBox{Name="analyticsRoleFilter",Width=200,DropDownStyle=ComboBoxStyle.DropDownList};f.Role.Items.Add("Tất cả vai trò");f.Role.Items.AddRange(FactoryRoles.Codes.Select(FactoryRoles.Name).Cast<object>().ToArray());f.Role.SelectedIndex=0;
            fleetAnalyticsExport=ExcelButton("Xuất báo cáo","fleetAnalyticsExport",160);
            bar.Controls.AddRange(new Control[]{f.Period,f.From,new Label{Text="→",AutoSize=true,Margin=new Padding(3,6,3,0)},f.To,f.Robot,f.Role,fleetAnalyticsExport});
            fleetAnalyticsExport.Click+=async(s,e)=>{
                if(!AnalyticsAvailable)return;
                var sheets=CurrentAnalyticsSheets();
                int index=fleetAnalyticsSections.SelectedIndex;
                await ExportReport(new[]{"Hieu_qua_van_hanh","Phan_bo_thoi_gian","Thong_ke_WAIT"}[index],sheets);
            };
            EventHandler change=(s,e)=>{
                if(analyticsBinding)return;f.From.Enabled=f.To.Enabled=f.Period.SelectedIndex==2;
                analyticsGeneration++;analyticsPollAt=0;analyticsSnapshot=null;RenderAnalytics();
            };
            foreach(var box in new[]{f.Period,f.Role,f.Robot})box.SelectedIndexChanged+=change;f.From.ValueChanged+=change;f.To.ValueChanged+=change;
        }
        private static TableLayoutPanel AnalyticsRoot(Control parent)
        {
            var root=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=5,Padding=new Padding(8)};
            root.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            root.RowStyles.Add(new RowStyle(SizeType.Absolute,50));root.RowStyles.Add(new RowStyle(SizeType.Absolute,100));
            root.RowStyles.Add(new RowStyle(SizeType.Percent,53));root.RowStyles.Add(new RowStyle(SizeType.Percent,47));root.RowStyles.Add(new RowStyle(SizeType.Absolute,28));
            parent.Controls.Add(root);return root;
        }
        private Label[] BuildAnalyticsKpis(Control parent,string[] titles,string[] icons)
        {
            var grid=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=4,RowCount=1,Margin=Padding.Empty};parent.Controls.Add(grid);
            var labels=new Label[4];
            for(int i=0;i<4;i++)
            {
                grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,25));
                var cell=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=2,RowCount=2,BackColor=Color.White,Margin=new Padding(4),Padding=new Padding(9),CellBorderStyle=TableLayoutPanelCellBorderStyle.None};
                cell.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,34));cell.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));cell.RowStyles.Add(new RowStyle(SizeType.Absolute,26));cell.RowStyles.Add(new RowStyle(SizeType.Percent,100));
                var icon=new PictureBox{Image=UiIcons.Create(icons[i],Color.RoyalBlue,28),SizeMode=PictureBoxSizeMode.CenterImage,Dock=DockStyle.Fill};icon.Disposed+=(s,e)=>icon.Image.Dispose();
                cell.Controls.Add(icon,0,0);cell.SetRowSpan(icon,2);
                cell.Controls.Add(new Label{Text=titles[i],Dock=DockStyle.Fill,AutoEllipsis=true,Font=new Font("Segoe UI",9.5f)},1,0);
                labels[i]=new Label{Text="—",Dock=DockStyle.Fill,AutoEllipsis=true,Font=new Font("Segoe UI",19,FontStyle.Bold),ForeColor=Color.FromArgb(29,71,110)};cell.Controls.Add(labels[i],1,1);grid.Controls.Add(cell,i,0);

            }
            return labels;
        }
        private static TableLayoutPanel AnalyticsColumns(Control parent,int columns)
        {
            var grid=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=columns,RowCount=1,Margin=Padding.Empty};
            for(int i=0;i<columns;i++)grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100f/columns));parent.Controls.Add(grid);return grid;
        }
        private static Panel AnalyticsPanel(TableLayoutPanel parent,int column,string title)
        {
            var group=new GroupBox{Text=title.Replace("&","&&"),Dock=DockStyle.Fill,BackColor=Color.White,Padding=new Padding(10,9,10,8),Margin=new Padding(4)};
            var panel=new Panel{Dock=DockStyle.Fill};group.Controls.Add(panel);parent.Controls.Add(group,column,0);return panel;
        }
        private void InitializeAnalytics()
        {
            analyticsTab=new TabPage("Thống kê đội robot"){Name="analyticsTab",BackColor=BackColor};mainTabs.TabPages.Add(analyticsTab);
            var root=AnalyticsRoot(analyticsTab);var filters=new Panel{Dock=DockStyle.Fill};root.Controls.Add(filters,0,0);BuildAnalyticsFilters(filters);
            fleetAnalyticsSections=new TabControl{Name="fleetAnalyticsSections",Dock=DockStyle.Fill};
            fleetEffectivenessPage=new TabPage("Hiệu quả"){BackColor=BackColor};fleetTimePage=new TabPage("Phân bổ thời gian"){BackColor=BackColor};fleetWaitPage=new TabPage("WAIT"){BackColor=BackColor};
            fleetAnalyticsSections.TabPages.AddRange(new[]{fleetEffectivenessPage,fleetTimePage,fleetWaitPage});root.Controls.Add(fleetAnalyticsSections,0,1);root.SetRowSpan(fleetAnalyticsSections,3);
            var body=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=4};body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            body.RowStyles.Add(new RowStyle(SizeType.Absolute,100));body.RowStyles.Add(new RowStyle(SizeType.Percent,52));body.RowStyles.Add(new RowStyle(SizeType.Absolute,42));body.RowStyles.Add(new RowStyle(SizeType.Percent,48));fleetEffectivenessPage.Controls.Add(body);
            var kpis=new Panel{Dock=DockStyle.Fill};body.Controls.Add(kpis,0,0);fleetKpis=BuildAnalyticsKpis(kpis,new[]{"Chuyến hoàn thành","Năng suất","Thời gian chuyến TB","Tỷ lệ thành công"},new[]{"route","trend","clock","robot"});
            var chartsHost=new Panel{Dock=DockStyle.Fill};body.Controls.Add(chartsHost,0,1);var charts=AnalyticsColumns(chartsHost,2);
            fleetCountChart=new AnalyticsChart{Name="fleetCountChart",Dock=DockStyle.Fill};AnalyticsPanel(charts,0,"Chuyến hoàn thành theo robot").Controls.Add(fleetCountChart);
            robotDistanceChart=new AnalyticsChart{Name="robotDistanceChart",Mode="distance",Dock=DockStyle.Fill};AnalyticsPanel(charts,1,"Quãng đường có hàng / chạy rỗng").Controls.Add(robotDistanceChart);
            var notes=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=2,RowCount=1};notes.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,60));notes.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,40));
            analyticsResultLabel=new Label{Name="analyticsResultLabel",Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleLeft,Font=new Font("Segoe UI",10.5f),AutoEllipsis=true,Padding=new Padding(8,0,0,0)};
            analyticsInterventionLabel=new Label{Name="analyticsInterventionLabel",Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleLeft,Font=new Font("Segoe UI",10.5f),AutoEllipsis=true};notes.Controls.Add(analyticsResultLabel,0,0);notes.Controls.Add(analyticsInterventionLabel,1,0);body.Controls.Add(notes,0,2);
            analyticsTable=ReportList("analyticsTable",new[]{"Robot","Hoàn thành","Chuyến/giờ","TG chuyến TB","Thành công","Phục hồi","Tiếp quản"},0);((BrightReportList)analyticsTable).ColumnWeights=new[]{.16,.13,.14,.17,.14,.13,.13};body.Controls.Add(analyticsTable,0,3);
            analyticsTable.DoubleClick+=(s,e)=>{if(analyticsTable.SelectedItems.Count>0)SelectAnalyticsRobot(analyticsTable.SelectedItems[0].Text);};
            var times=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=2};times.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));times.RowStyles.Add(new RowStyle(SizeType.Percent,55));times.RowStyles.Add(new RowStyle(SizeType.Percent,45));fleetTimePage.Controls.Add(times);
            var stateHost=new GroupBox{Text="Phân bổ thời gian theo robot",Dock=DockStyle.Fill,BackColor=Color.White};fleetStateChart=new AnalyticsChart{Name="fleetStateChart",Mode="states",Dock=DockStyle.Fill};stateHost.Controls.Add(fleetStateChart);times.Controls.Add(stateHost,0,0);
            analyticsTimeTable=ReportList("analyticsTimeTable",new[]{"Robot","Làm việc (s)","Chờ giao thông (s)","Chờ trạm (s)","Rảnh (s)","Đi/sạc (s)","Lỗi/phục hồi (s)","Thủ công (s)","Chưa xác định (s)"},0);times.Controls.Add(analyticsTimeTable,0,1);
            analyticsStatus=new Label{Dock=DockStyle.Fill,ForeColor=Color.SlateGray,AutoEllipsis=true};root.Controls.Add(analyticsStatus,0,4);
            mainTabs.SelectedIndexChanged+=(s,e)=>{if(mainTabs.SelectedTab==analyticsTab)analyticsPollAt=0;RenderAnalytics();};
            fleetAnalyticsSections.SelectedIndexChanged+=(s,e)=>RenderAnalytics();RenderAnalytics();
        }
        // Lọc để xem, không gọi robotSelector hoặc gửi lệnh đến ROS.
        private void SelectAnalyticsRobot(string id)
        {
            var box=fleetAnalyticsFilters.Robot;
            if(id==null||id=="all"){box.SelectedIndex=0;return;}
            if(!box.Items.Contains(id))box.Items.Add(id);box.SelectedItem=id;
        }
        private void ShowRobotAnalytics()
        {SelectAnalyticsRobot(showingRobotDetail ? SelectedRobotId:"all");mainTabs.SelectedTab=analyticsTab;fleetAnalyticsSections.SelectedTab=fleetEffectivenessPage;analyticsPollAt=0;}
        private void SyncAnalyticsRobots()
        {
            if(fleetClient==null||fleetAnalyticsFilters==null)return;
            foreach(var id in fleetClient.Catalog.Select(r=>r.Id).Concat(analyticsSnapshot==null ? new string[0]:analyticsSnapshot.Robots.Select(r=>r.RobotId)))
                if(!fleetAnalyticsFilters.Robot.Items.Contains(id))fleetAnalyticsFilters.Robot.Items.Add(id);
        }
        private bool AnalyticsAvailable {get{return analyticsSnapshot!=null&&fleetClient!=null&&fleetClient.IsRunning&&analyticsKey==fleetAnalyticsFilters.Key&&analyticsReceivedAt!=0&&Elapsed(analyticsReceivedAt)<=15000;}}
        private RobotAnalytics[] AnalyticsRows {get{return !AnalyticsAvailable ? new RobotAnalytics[0]:analyticsSnapshot.Robots.Where(r=>AnalyticsRobotCode=="all"||r.RobotId==AnalyticsRobotCode).ToArray();}}
        private void TickAnalytics()
        {
            if(analyticsTab==null||closing||mainTabs.SelectedTab!=analyticsTab)return;
            if(!fleetClient.IsRunning||!IsFactoryLayout){RenderAnalytics();return;}
            if(analyticsPolling||analyticsPollAt!=0&&Elapsed(analyticsPollAt)<5000)return;
            var client=fleetClient.GetRobot("robot_1").Control;if(!client.Snapshot.IsFresh||!client.Snapshot.LayoutMatches)return;
            analyticsPollAt=Stopwatch.GetTimestamp();_ = PollAnalytics(client);
        }
        private async Task PollAnalytics(UdpControlClient client)
        {
            analyticsPolling=true;long generation=analyticsGeneration,session=client.Snapshot.SessionId;var f=fleetAnalyticsFilters;string key=f.Key;
            try{
                var data=await client.GetAnalyticsAsync(f.Scope,f.Start,f.End,f.RoleCode);
                if(closing||!fleetClient.IsRunning||client.Snapshot.SessionId!=session||generation!=analyticsGeneration||f.Key!=key)return;
                analyticsSnapshot=data;analyticsKey=key;analyticsReceivedAt=Stopwatch.GetTimestamp();RenderAnalytics();
            }catch(Exception e){if(!closing&&generation==analyticsGeneration&&fleetClient.IsRunning){RenderAnalytics();analyticsStatus.Text="Chưa tải được thống kê: "+e.Message;}}
            finally{analyticsPolling=false;}
        }
        private void ResetAnalytics()
        {
            analyticsGeneration++;analyticsSnapshot=null;analyticsKey=null;analyticsReceivedAt=analyticsPollAt=0;
            if(fleetAnalyticsFilters!=null){analyticsBinding=true;try{fleetAnalyticsFilters.Robot.Items.Clear();fleetAnalyticsFilters.Robot.Items.Add("Toàn đội");fleetAnalyticsFilters.Robot.SelectedIndex=0;}finally{analyticsBinding=false;}}
            RenderAnalytics();ResetWaitViews();
        }
        private static string AnalyticsDuration(double? seconds)
        {if(!seconds.HasValue)return "—";var t=TimeSpan.FromSeconds(Math.Max(0,seconds.Value));return t.TotalHours>=1 ? ((int)t.TotalHours)+":"+t.Minutes.ToString("00")+":"+t.Seconds.ToString("00"):((int)t.TotalMinutes).ToString("00")+":"+t.Seconds.ToString("00");}
        private static string AnalyticsNumber(double? value,string format="0.0"){return value.HasValue ? value.Value.ToString(format,CultureInfo.CurrentCulture):"—";}
        private void RenderAnalytics()
        {
            if(fleetKpis==null)return;SyncAnalyticsRobots();var rows=AnalyticsRows;bool available=AnalyticsAvailable;
            if(available&&fleetAnalyticsFilters.Period.SelectedIndex!=2){analyticsBinding=true;try{fleetAnalyticsFilters.From.Value=analyticsSnapshot.FromUtc.ToLocalTime();fleetAnalyticsFilters.To.Value=analyticsSnapshot.ToUtc.ToLocalTime();}finally{analyticsBinding=false;}}
            long done=rows.Sum(r=>r.Counts[0]),failed=rows.Sum(r=>r.Counts[1]),samples=rows.Sum(r=>r.DurationSamples);double duration=rows.Sum(r=>r.DurationSum);
            fleetKpis[0].Text=available ? done.ToString():"—";fleetKpis[1].Text=available ? AnalyticsNumber(analyticsSnapshot.Hours>0 ? (double?)done/analyticsSnapshot.Hours:null)+" chuyến/giờ":"—";
            fleetKpis[2].Text=AnalyticsDuration(samples>0 ? (double?)duration/samples:null);fleetKpis[3].Text=available&&done+failed>0 ? AnalyticsNumber(100.0*done/(done+failed))+"%":"—";
            fleetCountChart.Rows=fleetStateChart.Rows=robotDistanceChart.Rows=rows;fleetCountChart.Invalidate();fleetStateChart.Invalidate();robotDistanceChart.Invalidate();
            analyticsResultLabel.Text=!available ? "—":"Thất bại: "+failed+" · Hủy chủ động: "+rows.Sum(r=>r.Counts[2])+" · P95: "+(rows.Length==1 ? AnalyticsDuration(rows[0].P95):"xem theo robot");
            analyticsInterventionLabel.Text=!available ? "—":"Tự phục hồi: "+rows.Sum(r=>r.Counts[3])+" · Tiếp quản thủ công: "+rows.Sum(r=>r.Counts[4]);
            analyticsTable.BeginUpdate();analyticsTable.Items.Clear();analyticsTimeTable.BeginUpdate();analyticsTimeTable.Items.Clear();
            foreach(var r in rows){analyticsTable.Items.Add(new ListViewItem(new[]{r.RobotId,r.Counts[0].ToString(),AnalyticsNumber(analyticsSnapshot.Rate(r)),AnalyticsDuration(r.Mean),r.SuccessRate.HasValue ? AnalyticsNumber(r.SuccessRate)+"%":"—",r.Counts[3].ToString(),r.Counts[4].ToString()}));analyticsTimeTable.Items.Add(new ListViewItem(new[]{r.RobotId}.Concat(r.Seconds.Select(v=>v.ToString("0.00",CultureInfo.CurrentCulture))).ToArray()));}
            analyticsTable.EndUpdate();analyticsTimeTable.EndUpdate();fleetAnalyticsExport.Enabled=available&&rows.Length>0;
            analyticsStatus.Text=available ? String.Format("{0:dd/MM HH:mm:ss} → {1:dd/MM HH:mm:ss} · {2} · Cập nhật {3:HH:mm:ss}",analyticsSnapshot.FromUtc.ToLocalTime(),analyticsSnapshot.ToUtc.ToLocalTime(),AnalyticsRobotCode=="all" ? "Toàn đội":AnalyticsRobotCode,analyticsSnapshot.GeneratedUtc.ToLocalTime()):fleetClient==null||!fleetClient.IsRunning ? "Chưa kết nối ROS":"Đang chờ thống kê phù hợp…";
            RenderWaitViews();
        }
        private ReportSheet[] CurrentAnalyticsSheets()
        {
            if(!AnalyticsAvailable)return new ReportSheet[0];
            var sheets=AnalyticsSheets(analyticsSnapshot,AnalyticsRobotCode=="all" ? null:AnalyticsRobotCode);
            return new[]{sheets[fleetAnalyticsSections.SelectedIndex]};
        }
        // Ba bảng có ba mục đích; nút Xuất chỉ lấy bảng thuộc trang đang xem.
        private ReportSheet[] AnalyticsSheets(AnalyticsSnapshot data,string id)
        {
            var rows=data.Robots.Where(r=>id==null||r.RobotId==id).ToArray();
            string scope=String.Format("{0:dd/MM/yyyy HH:mm:ss} → {1:dd/MM/yyyy HH:mm:ss} · {2} · {3}",data.FromUtc.ToLocalTime(),data.ToUtc.ToLocalTime(),id??"Toàn đội",fleetAnalyticsFilters.Role.Text);
            var summary=new ReportSheet{Name="Hieu qua",Title="HIỆU QUẢ VẬN HÀNH ROBOT",Scope=scope,Headers=new[]{"Robot","Phân công","Thành công","Thất bại","Hủy chủ động","Chuyến/giờ","TG chuyến TB (s)","P95 (s)","Số mẫu","Thành công (%)","Có hàng (m)","Chạy rỗng (m)","Phục hồi","Tiếp quản"},Widths=new double[]{16,32,16,16,18,18,22,18,14,20,18,18,18,18}};
            summary.Notes.Add("Tỷ lệ thành công không tính các chuyến hủy chủ động. P95 được báo cáo riêng cho từng robot, không lấy trung bình các P95.");
            var states=new ReportSheet{Name="Phan bo thoi gian",Title="PHÂN BỔ THỜI GIAN ROBOT",Scope=scope,Headers=new[]{"Robot","Làm việc (s)","Chờ giao thông (s)","Chờ trạm (s)","Rảnh (s)","Đi/sạc (s)","Lỗi/phục hồi (s)","Thủ công (s)","Chưa xác định (s)","Làm việc hữu ích (%)"},Widths=new double[]{16,18,22,18,16,18,22,18,24,24}};
            states.Notes.Add("Mỗi thời điểm thuộc một trạng thái. WAIT riêng gồm cả Auto và thủ công, không cộng lại vào cơ cấu này.");
            var waits=new ReportSheet{Name="Tong hop WAIT",Title="THỐNG KÊ TRẠNG THÁI WAIT",Scope=scope,Headers=new[]{"Robot","Số lượt kết thúc","Tổng WAIT (s)","Trung bình (s)","Lâu nhất (s)","Gián đoạn"},Widths=new double[]{16,22,20,20,20,18}};
            waits.Notes.Add("WAIT = dừng nhường xe khác có bằng chứng từ điều phối và odom, xác nhận 0,3 giây rồi tính từ mẫu dừng đầu. Chỉ cộng lượt đã kết thúc bình thường; không gộp phép đo WAIT kiểu cũ, lượt đang chờ hoặc bị ngắt.");
            foreach(var r in rows){summary.Rows.Add(new object[]{r.RobotId,FactoryRoles.Name(r.Role),r.Counts[0],r.Counts[1],r.Counts[2],data.Rate(r),r.Mean,r.P95,r.DurationSamples,r.SuccessRate,r.Distance[0],r.Distance[1],r.Counts[3],r.Counts[4]});states.Rows.Add(new object[]{r.RobotId,r.Seconds[0],r.Seconds[1],r.Seconds[2],r.Seconds[3],r.Seconds[4],r.Seconds[5],r.Seconds[6],r.Seconds[7],r.UsefulPercent});waits.Rows.Add(new object[]{r.RobotId,r.WaitAvailable ? (object)r.WaitCount:null,r.WaitAvailable ? (object)r.WaitTotal:null,r.WaitMean,r.WaitAvailable&&r.WaitCount>0 ? (object)r.WaitMaximum:null,r.WaitAvailable ? (object)r.WaitInterrupted:null});}
            return new[]{summary,states,waits};
        }
    }
}
