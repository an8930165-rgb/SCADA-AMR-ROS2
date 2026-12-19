// 05 · Sản xuất tự động
// Hiển thị công đoạn, phân công và trạng thái hàng từ ROS. SCADA gửi yêu cầu; bộ lập lịch sản xuất nằm ở ROS.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using System.Windows.Forms;
using SCADA_AMR.Models;
using SCADA_AMR.Networking;
using SCADA_AMR.Services;

namespace SCADA_AMR
{
    public partial class Form1
    {
        #region Khối A · Nhận snapshot, hiển thị và điều khiển nhà máy nhiều công đoạn
        private FactorySnapshot factorySnapshot;
        private TabPage factoryTab, regularInventoryTab;
        private ListView factoryStations;
        private readonly Label[] productionValues=new Label[4];
        private Label productionStock;
        private Label factorySummary;
        private readonly List<WarehouseEvent> factoryLog=new List<WarehouseEvent>();
        private long factoryAt,factoryPollAt,factoryCursor;
        private string factorySession,factoryJobs;
        private bool factoryPolling,factoryMutating,factoryRoleBinding,factoryRolesLoaded;
        private bool IsFactoryLayout { get { return loadedLayout!=null && loadedLayout.LayoutId=="factory"; } }
        private bool FactoryFresh { get { return factorySnapshot!=null && (Stopwatch.GetTimestamp()-factoryAt)*1000.0/Stopwatch.Frequency<2500; } }
        private bool FactoryManualLocked { get { return IsFactoryLayout && SelectedRobotControlMode!="manual"; } }

        private void InitializeFactory()
        {
            regularInventoryTab=mainTabs.TabPages.Cast<TabPage>().FirstOrDefault(t=>t.Name=="inventoryTab");
            factoryTab=new TabPage("Sản xuất nhà máy") {Name="factoryTab",BackColor=Color.White,Padding=new Padding(8)};
            var layout=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=4};
            layout.RowStyles.Add(new RowStyle(SizeType.Absolute,48));layout.RowStyles.Add(new RowStyle(SizeType.Absolute,104));
            layout.RowStyles.Add(new RowStyle(SizeType.Percent,100));layout.RowStyles.Add(new RowStyle(SizeType.Absolute,36));factoryTab.Controls.Add(layout);
            var heading=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=2,RowCount=1};heading.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));heading.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,190));
            factorySummary=MakeLabel("TỔNG QUAN SẢN XUẤT","factorySummary");factorySummary.Font=new Font(Font.FontFamily,14,FontStyle.Bold);factorySummary.Dock=DockStyle.Fill;
            var export=ExcelButton("Xuất sản xuất","exportFactoryButton",180);export.Click+=(s,e)=>ExportFactory();
            heading.Controls.Add(factorySummary,0,0);heading.Controls.Add(export,1,0);layout.Controls.Add(heading,0,0);
            var cards=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=4,RowCount=1,Margin=new Padding(0,4,0,12)};
            string[] titles={"ĐÃ NHẬP","TRÊN MÁY","ĐÃ XUẤT","CÒN TRONG HỆ THỐNG"};
            Color[] colors={Color.FromArgb(229,239,250),Color.FromArgb(255,243,218),Color.FromArgb(226,242,233),Color.FromArgb(238,234,251)};
            for(int i=0;i<4;i++)
            {
                cards.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,25));
                var card=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=1,RowCount=2,BackColor=colors[i],Padding=new Padding(9,6,9,4),Margin=new Padding(0,0,i==3 ? 0 : 10,0)};
                card.RowStyles.Add(new RowStyle(SizeType.Absolute,25));card.RowStyles.Add(new RowStyle(SizeType.Percent,100));
                var title=MakeLabel(titles[i],"productionTitle"+i);title.Font=new Font(Font.FontFamily,9,FontStyle.Bold);title.Dock=DockStyle.Fill;
                productionValues[i]=MakeLabel("—","productionValue"+i);productionValues[i].Font=new Font(Font.FontFamily,23,FontStyle.Bold);productionValues[i].Dock=DockStyle.Fill;
                card.Controls.Add(title,0,0);card.Controls.Add(productionValues[i],0,1);cards.Controls.Add(card,i,0);
            }
            layout.Controls.Add(cards,0,1);
            factoryStations=ReportList("factoryStations",new[]{"Công đoạn","Chờ IN","Trên máy","Chờ OUT","Đã hoàn tất","Trạng thái"},0);
            layout.Controls.Add(factoryStations,0,2);
            productionStock=MakeLabel("Đơn vị: kiện","productionStock");productionStock.Dock=DockStyle.Fill;productionStock.TextAlign=ContentAlignment.MiddleCenter;layout.Controls.Add(productionStock,0,3);
        }
        private void ResetFactoryView()
        {
            factorySnapshot=null;factorySession=null;factoryCursor=0;factoryAt=0;factoryJobs=null;factoryLog.Clear();
            mapControl.SetFactoryInventory(null,false);
            if(factoryStations!=null)factoryStations.Items.Clear();
        }
        private void BindFactoryRoles(bool factory)
        {
            if(warehouseRoleSelector==null || factoryRolesLoaded==factory) return;
            factoryRoleBinding=true;
            try { warehouseRoleSelector.Items.Clear();warehouseRoleSelector.Items.AddRange((factory ? FactoryRoles.Codes.Select(FactoryRoles.Name) : WarehouseRoles.Codes.Select(WarehouseRoles.Name)).Cast<object>().ToArray());factoryRolesLoaded=factory;roleEditorKey=null; }
            finally {factoryRoleBinding=false;}
        }
        private void RenderFactoryRoleEditor()
        {
            warehouseRoleToolbar.Visible=true;
            var r=factorySnapshot==null ? null : factorySnapshot.Robots.FirstOrDefault(x=>x.RobotId==SelectedRobotId);
            string key=r==null ? null : factorySnapshot.SessionId+":"+r.RobotId+":"+r.AssignmentRevision;
            if(roleEditorKey!=key) { roleEditorKey=key;warehouseRoleSelector.SelectedIndex=r==null ? -1 : Array.IndexOf(FactoryRoles.Codes,r.PendingRole ?? r.Role); }
            bool ready=FactoryFresh && fleetClient.IsRunning && r!=null && !factoryMutating && controlClient!=null && controlClient.Snapshot.IsFresh && controlClient.Snapshot.LayoutMatches;
            warehouseRoleSelector.Enabled=ready;
            string selected=warehouseRoleSelector.SelectedIndex<0 ? null : FactoryRoles.Codes[warehouseRoleSelector.SelectedIndex];
            applyWarehouseRoleButton.Enabled=ready && selected!=null && selected!=(r.PendingRole ?? r.Role);
            warehouseRoleStatus.Text=r==null ? "Chờ phân công ROS" : r.RobotId+" · "+FactoryRoles.Name(r.Role)+(r.PendingRole==null ? "" : " → "+FactoryRoles.Name(r.PendingRole));
            hints.SetToolTip(warehouseRoleStatus,warehouseRoleStatus.Text+". Chỉ nhận chuyến trong nhóm được giao; chỉ Hỗ trợ toàn nhà máy được nhận mọi chặng. Hoàn tất chuyến hiện tại rồi mới đổi phân công.");
        }
        private void SetPackingLabels(bool factory)
        {
            if(packingStatusGroup==null || packingStatusGroup.Controls.Count==0)return;
            var grid=packingStatusGroup.Controls[0] as TableLayoutPanel;if(grid==null)return;
            var labels=factory ? new[]{"Nguyên liệu đã cấp","Thành phẩm đã xuất","Hàng trong hệ thống"} : new[]{"Chờ đóng gói","Đang đóng gói","Đã đóng gói chờ xuất"};
            for(int i=0;i<3;i++) {var label=grid.GetControlFromPosition(1,i);if(label!=null)label.Text=labels[i];}
        }
        private void TickFactory()
        {
            if(factoryTab==null)return;
            if(IsFactoryLayout)
            {
                if(regularInventoryTab!=null && mainTabs.TabPages.Contains(regularInventoryTab))mainTabs.TabPages.Remove(regularInventoryTab);
                if(!mainTabs.TabPages.Contains(factoryTab))mainTabs.TabPages.Add(factoryTab);
                RenderFactory();
            }
            else
            {
                if(mainTabs.TabPages.Contains(factoryTab))mainTabs.TabPages.Remove(factoryTab);
                if(regularInventoryTab!=null && !mainTabs.TabPages.Contains(regularInventoryTab))mainTabs.TabPages.Add(regularInventoryTab);
                return;
            }
            if(factoryPolling || closing || factoryMutating)return;
            var robot=fleetClient.GetRobot("robot_1");var client=robot==null ? null : robot.Control;
            if(client==null || !client.Snapshot.IsRunning || !client.Snapshot.IsFresh || !client.Snapshot.LayoutMatches)return;
            long now=Stopwatch.GetTimestamp();if(factoryPollAt!=0 && (now-factoryPollAt)*1000.0/Stopwatch.Frequency<ScadaRefreshRates.InventoryMilliseconds)return;
            factoryPollAt=now;_ = PollFactory(client);
        }
        // Hỏi snapshot và các trang sự kiện; kiểm tra phiên trước khi ghép dữ liệu vào giao diện.
        // Đọc snapshot hoàn chỉnh trước khi vẽ, tránh ghép hàng/chuyến thuộc hai revision.
        private async Task PollFactory(UdpControlClient client)
        {
            factoryPolling=true;long connectionSession=client.Snapshot.SessionId;
            try
            {
                var snapshot=await client.GetFactoryAsync();
                if(closing || !fleetClient.IsRunning || !client.Snapshot.IsRunning || client.Snapshot.SessionId!=connectionSession || !IsFactoryLayout || snapshot.LayoutRevision!=loadedLayout.Revision)return;
                if(factorySession==snapshot.SessionId && factorySnapshot!=null && snapshot.Revision<factorySnapshot.Revision)return;
                if(factorySession!=snapshot.SessionId) {factorySession=snapshot.SessionId;factoryCursor=0;factoryLog.Clear();}
                factorySnapshot=snapshot;factoryAt=Stopwatch.GetTimestamp();RenderFactory();
                bool changed=false;
                for(int page=0;page<4 && factoryCursor<snapshot.LastEvent;page++)
                {
                    var events=await client.GetFactoryEventsAsync(snapshot.SessionId,factoryCursor);
                    if(closing || !fleetClient.IsRunning || !client.Snapshot.IsRunning || client.Snapshot.SessionId!=connectionSession || factorySession!=events.SessionId)return;
                    if(events.FirstEvent>factoryCursor+1)AddEvent("WARN","Nhật ký nhà máy đã vượt cửa sổ lưu; có khoảng thiếu trước "+events.FirstEvent);
                    foreach(var entry in events.Events)if(entry.Sequence>factoryCursor)factoryLog.Add(entry);
                    factoryCursor=events.NextCursor;while(factoryLog.Count>1000)factoryLog.RemoveAt(0);changed=true;
                }
                ObserveAutomaticHistory(snapshot,factoryLog);
                if(changed)RefreshTrips();
            }
            catch(Exception e) {if(!closing && fleetClient.IsRunning && client.Snapshot.SessionId==connectionSession)hints.SetToolTip(autoStateLabel,"Chưa đồng bộ nhà máy: "+e.Message);}
            finally {factoryPolling=false;}
        }
        // Gửi yêu cầu Auto/phân công qua UDP và chờ phản hồi từ gateway.
        // ACK chỉ xác nhận yêu cầu; số hàng và trạng thái phải đợi snapshot ROS tiếp theo.
        private async Task SendFactoryAction(string action,string role=null,long? assignmentRevision=null)
        {
            if(factoryMutating || !IsFactoryLayout || !FactoryFresh || controlClient==null)return;
            var client=controlClient;string session=factorySnapshot.SessionId;factoryMutating=true;RenderFactory();
            try {await client.FactoryControlAsync(session,action,role,assignmentRevision);if(!closing)AddEvent("INFO","Nhà máy · "+action+" · "+client.Snapshot.RobotId);}
            catch(Exception e) {if(!closing)AddEvent("WARN","Nhà máy: "+FactoryReason(e.Message));}
            finally {factoryMutating=false;factoryPollAt=0;roleEditorKey=null;if(!closing){RenderFactory();RenderControl();}}
        }
        // Chuyển snapshot sản xuất ROS sang bảng/nhãn; SCADA không tự cộng trừ hàng.
        private void RenderFactory()
        {
            if(factoryTab==null || !IsFactoryLayout)return;
            bool fresh=FactoryFresh && fleetClient.IsRunning;
            autoStateLabel.Tag=factorySnapshot==null ? null : factorySnapshot.Mode;
            int faults=factorySnapshot==null ? 0 : factorySnapshot.Robots.Count(r=>(r.Phase=="fault" || r.NavigationState=="fault"));
            autoStateLabel.Text=!fresh ? "Chế độ ROS: chờ đồng bộ" : "Chế độ ROS: "+ModeText(factorySnapshot.Mode)+(faults==0 ? "" : " · "+faults+" robot cần xử lý");
            autoStateLabel.ForeColor=fresh && faults==0 && String.IsNullOrEmpty(factorySnapshot.Status) ? HealthyColor : WarningColor;
            bool ready=fresh && controlClient!=null && controlClient.Snapshot.IsFresh && controlClient.Snapshot.LayoutMatches && !factoryMutating;
            autoStartButton.Enabled=ready && !EmergencyStopHeld && (!factorySnapshot.Running || factorySnapshot.Robots.Any(r=>(r.Phase=="fault" || r.NavigationState=="fault") || r.Suspended));
            autoPauseButton.Enabled=ready && !EmergencyStopHeld && factorySnapshot.Running;
            autoCancelButton.Enabled=ready && SelectedRobotAutomatic && !EmergencyStopHeld && factorySnapshot.Robots.Any(r=>r.RobotId==SelectedRobotId && r.TaskId!=null && r.Phase!="fault");
            RenderRoleEditor();RenderOperationSummary();mapControl.SetFactoryInventory(factorySnapshot,fresh);
            SetPackingLabels(true);packingStatusGroup.Visible=false; // Tổng hợp hàng hóa chỉ ở tab Sản xuất.
            packingStatusGroup.Text=factorySnapshot==null || fresh ? "TỔNG QUAN SẢN XUẤT" : "SẢN XUẤT · dữ liệu cũ";
            for(int i=0;i<3;i++) {packingCountLabels[i].Text=factorySnapshot==null ? "—" : factorySnapshot.Totals[i].ToString();packingCountLabels[i].ForeColor=fresh ? HealthyColor : MissingColor;packingColorBadges[i].BackColor=fresh ? HealthyColor : MissingColor;}
            var state=factorySnapshot;
            factorySummary.Text="TỔNG QUAN SẢN XUẤT"+(state==null ? " · chưa có dữ liệu" : fresh ? "" : " · dữ liệu cũ");
            long[] totals=state==null ? null : new[]{state.Totals[0],(long)state.Stations.Count(b=>b.ProcessState>0),state.Totals[1],state.Totals[2]};
            for(int i=0;i<4;i++){productionValues[i].Text=totals==null ? "—" : totals[i].ToString();productionValues[i].ForeColor=fresh ? new[]{Color.SteelBlue,Color.DarkGoldenrod,HealthyColor,Color.SlateBlue}[i] : MissingColor;}
            productionStock.Text=state==null ? "Đơn vị: kiện" : String.Format("Chờ IN: {0} kiện     ·     Chờ OUT: {1} kiện     ·     Trên robot: {2} kiện",state.Stations.Sum(b=>b.Input),state.Stations.Sum(b=>b.Output),state.Cargo.Count(n=>n>0));
            string key=state==null ? "none" : state.SessionId+":"+state.Revision+":"+fresh;
            if(factoryJobs==key)return;factoryJobs=key;
            factoryStations.BeginUpdate();factoryStations.Items.Clear();
            if(state!=null)for(int i=0;i<state.Stations.Length;i++)
            {
                var b=state.Stations[i];var row=new ListViewItem(new[]{(i+1).ToString("00")+". "+FactoryRoles.StationNames[i],b.Input.ToString(),(b.ProcessState>0 ? 1 : 0).ToString(),b.Output.ToString(),i==0 ? "—" : b.Completed.ToString(),ProductionState(i,b)});
                row.ForeColor=fresh ? ForeColor : MissingColor;factoryStations.Items.Add(row);
            }
            factoryStations.EndUpdate();
        }
        // Phase nghiệp vụ giữ nguyên để không cộng/trừ hàng hai lần;
        // trạng thái điều hướng mới quyết định dòng đang đi/chờ/phục hồi.
        private static string FactoryNavigationText(FactoryRobot robot)
        {
            if(robot.ControlMode=="taking_over")return "Đang tiếp quản robot";
            if(robot.ControlMode=="manual")return robot.TaskId==null ? "Điều khiển thủ công" : "Thủ công · giữ nhiệm vụ";
            if (robot.Phase != "travel" && robot.Phase != "request") return PhaseText(robot.Phase);
            switch(robot.NavigationState)
            {
                case "waiting_data": return "Chờ dữ liệu ROS";
                case "recovering": return "Đang phục hồi điều hướng";
                case "waiting_traffic": return "Chờ quyền di chuyển";
                case "fault": return "Lỗi điều hướng";
                case "unknown": return "Chưa xác minh điều hướng";
                case "canceling": return "Đang dừng điều hướng";
                case "arrived": return robot.Phase == "travel" ? "Đã tới đích · chờ xác nhận" : PhaseText(robot.Phase);
                default: return PhaseText(robot.Phase);
            }
        }
        private static string FactoryReason(string reason)
        {if(String.IsNullOrEmpty(reason))return "";if(reason.StartsWith("waiting_dock:"))return "Chờ quyền dock "+reason.Substring(13);if(reason.StartsWith("retrying_navigation:"))return "Chờ thử lại đường: "+reason.Substring(20);return WarehouseReason(reason);}
        private static string FactoryEvent(string kind)
        {switch(kind){case "raw_feed":return "Cấp nguyên liệu";case "assigned":return "Giao chuyến";case "pickup":return "Lấy tại OUT";case "delivery":return "Giao tại IN";case "processing":return "Bắt đầu gia công";case "processed":return "Hoàn tất gia công";case "shipping":return "Xuất thành phẩm";default:return EventText(kind);}}
        private async void ExportFactory()
        { await ExportReport("San_xuat",ProductionSheets()); }
        #endregion

        #region Khối B · Panel vận hành và các hàm trình bày dùng chung
        private ComboBox inventoryFilter, warehouseRoleSelector;
        private Button applyWarehouseRoleButton;
        private Label warehouseRoleStatus;
        private FlowLayoutPanel warehouseRoleToolbar;
        private string roleEditorKey;
        private Button autoStartButton, autoPauseButton, autoCancelButton, manualTakeoverButton;
        private Label autoStateLabel, inventorySummary;
        private GroupBox packingStatusGroup;
        private TableLayoutPanel operationSideLayout;
        private Label[] packingCountLabels;
        private Panel[] packingColorBadges;
        private string packingSnapshotKey;
        private int[] packingCounts;
        private ListView inventoryList, inventoryRobots, inventoryEvents;
        private WarehouseSnapshot warehouseSnapshot;
        private readonly List<WarehouseEvent> warehouseLog = new List<WarehouseEvent>();
        private string warehouseSession;
        private string renderedWarehouseJobs;
        private long warehouseAt, warehousePollAt, warehouseCursor, renderedWarehouseRevision = -1;
        private bool warehousePolling, warehouseMutating;
        private bool WarehouseFresh { get { return warehouseSnapshot != null && (Stopwatch.GetTimestamp()-warehouseAt)*1000.0/Stopwatch.Frequency < 2500; } }
        // Tab đang xem không phải chế độ ROS. Chỉ snapshot ROS xác nhận mới mở lệnh tay.
        private bool ManualControlsLocked { get { return EmergencyStopHeld || FactoryManualLocked ||
            (!IsFactoryLayout && loadedLayout != null && loadedLayout.LayoutId == "regular" &&
             SelectedRobotControlMode != "manual"); } }

        private void ResetWarehouseView()
        {
            warehouseSnapshot = null; warehouseSession = null; warehouseCursor = 0;
            warehouseAt = 0; renderedWarehouseRevision = -1; roleEditorKey = null; warehouseLog.Clear();
            mapControl.SetWarehouseInventory(null, false);
            RenderPackingStatus(null, false, loadedLayout != null && loadedLayout.LayoutId == "regular");
            RenderRoleEditor(); RenderInventoryEvents();
        }
        // Dựng panel Auto dùng chung. Tên hàm cũ được giữ vì các partial Form1 cùng gọi nó.
        private void InitializeWarehouse()
        {
            var title=MakeLabel("VẬN HÀNH ĐỘI ROBOT","autoOperationsCaption");
            title.Size=new Size(280,18);title.Font=new Font(Font,FontStyle.Bold);
            automaticOperationsPanel.Controls.Add(title);
            var tools=new FlowLayoutPanel {Name="automaticActions",Width=280,Height=32,
                WrapContents=false,Margin=Padding.Empty};
            autoStartButton=MakeButton("Chạy","autoStartButton",137);
            autoPauseButton=MakeButton("Tạm dừng","autoPauseButton",137);
            tools.Controls.AddRange(new Control[]{autoStartButton,autoPauseButton});
            tools.SizeChanged+=(s,e)=>FitActionRow(tools);automaticOperationsPanel.Controls.Add(tools);
            autoCancelButton=MakeButton("Hủy tác vụ robot đang chọn","autoCancelButton",280);
            autoCancelButton.Height=30;autoCancelButton.Margin=Padding.Empty;
            automaticOperationsPanel.Controls.Add(autoCancelButton);
            BuildRoleToolbar();
            operationTripGroup=new GroupBox {Name="operationTripGroup",Text="CHUYẾN HIỆN TẠI",
                Width=280,Height=60,Margin=new Padding(0,4,0,2),Padding=new Padding(7,3,7,3)};
            operationTripLabel=MakeLabel("Chưa có nhiệm vụ.","operationTripLabel");operationTripLabel.Dock=DockStyle.Fill;
            operationTripGroup.Controls.Add(operationTripLabel);automaticOperationsPanel.Controls.Add(operationTripGroup);
            autoStartButton.Click+=async(s,e)=>await SendWarehouseAction("auto_start");
            autoPauseButton.Click+=async(s,e)=>await SendWarehouseAction("auto_pause");
            autoCancelButton.Click+=async(s,e)=>await SendWarehouseAction("auto_cancel");
            hints.SetToolTip(autoPauseButton,"Ngừng cấp nhiệm vụ mới, hoàn thành chuyến đang mang hàng.");
            hints.SetToolTip(manualTakeoverButton,"Chỉ tiếp quản robot đang chọn; các xe khác vẫn Auto. Giữ nguyên hàng và nhiệm vụ để tiếp tục khi trả về tự động.");
            hints.SetToolTip(autoCancelButton,"Chỉ hủy tác vụ của robot đang chọn. Các robot khác tiếp tục.");
            BuildPackingStatusPanel();BuildInventoryTab();FitSidebarWidths(automaticOperationsPanel);RenderWarehouse();
        }
        private void RenderOperationSummary()
        {
            if(operationTripLabel==null)return;
            autoCancelButton.Text="Hủy tác vụ · "+SelectedRobotId;
            operationTripGroup.Text="CHUYẾN HIỆN TẠI · "+SelectedRobotId;
            string detail="Chưa có nhiệm vụ.";
            if(IsFactoryLayout && factorySnapshot!=null)
            {
                var r=factorySnapshot.Robots.FirstOrDefault(x=>x.RobotId==SelectedRobotId);
                detail=!FactoryFresh ? "Chờ dữ liệu nhà máy còn mới." : r==null || r.TaskId==null ? "Robot đang chờ nhiệm vụ." :
                    (r.Source ?? "—")+" → "+(r.Destination ?? "—")+"\n"+FactoryNavigationText(r);
            }
            else if(loadedLayout!=null && loadedLayout.LayoutId=="regular" && warehouseSnapshot!=null)
            {
                var r=warehouseSnapshot.Robots.FirstOrDefault(x=>x.RobotId==SelectedRobotId);
                detail=!WarehouseFresh ? "Chờ dữ liệu kho còn mới." : r==null || r.TaskId==null ? "Robot đang chờ nhiệm vụ." :
                    (r.Station ?? "—")+"\n"+PhaseText(r.Phase);
            }
            operationTripLabel.Text=detail;hints.SetToolTip(operationTripLabel,detail);
        }
        // Tạo bộ chọn nhiệm vụ; yêu cầu đổi vai trò vẫn cần ROS xác nhận.
        private void BuildRoleToolbar()
        {
            // Phân công nằm trong tab Tự động, không thêm hàng phía trên map.
            warehouseRoleToolbar = new FlowLayoutPanel { Name="warehouseRoleToolbar",
                FlowDirection=FlowDirection.TopDown,WrapContents=false,Width=280,Height=94,
                Margin=new Padding(0,2,0,2),Padding=Padding.Empty };
            var title=MakeLabel("PHÂN CÔNG ROBOT ĐANG CHỌN","warehouseRoleTitle");
            title.Size=new Size(280,16); title.Font=new Font(Font,FontStyle.Bold);
            warehouseRoleSelector=new ComboBox {Name="warehouseRoleSelector",Width=280,
                DropDownStyle=ComboBoxStyle.DropDownList,Margin=new Padding(0,0,0,2)};
            warehouseRoleSelector.Items.AddRange(WarehouseRoles.Codes.Select(WarehouseRoles.Name).Cast<object>().ToArray());
            applyWarehouseRoleButton=MakeButton("Áp dụng phân công","applyWarehouseRoleButton",280);
            applyWarehouseRoleButton.Height=26;applyWarehouseRoleButton.Margin=new Padding(0,0,0,2);
            warehouseRoleStatus=MakeLabel("Chờ đồng bộ phân công","warehouseRoleStatus");
            warehouseRoleStatus.Size=new Size(280,18);
            warehouseRoleToolbar.Controls.AddRange(new Control[]{title,warehouseRoleSelector,applyWarehouseRoleButton,warehouseRoleStatus});
            automaticOperationsPanel.Controls.Add(warehouseRoleToolbar);
            warehouseRoleToolbar.SizeChanged+=(s,e)=>FitSidebarWidths(warehouseRoleToolbar);
            warehouseRoleSelector.SelectedIndexChanged += (s,e) => RenderRoleEditor();
            applyWarehouseRoleButton.Click += async (s,e) =>
            {
                if (IsFactoryLayout) { var fr=factorySnapshot==null ? null : factorySnapshot.Robots.FirstOrDefault(r=>r.RobotId==SelectedRobotId); if(fr!=null && warehouseRoleSelector.SelectedIndex>=0) await SendFactoryAction("assign_role",FactoryRoles.Codes[warehouseRoleSelector.SelectedIndex],fr.AssignmentRevision); return; }
                var row=warehouseSnapshot == null ? null : warehouseSnapshot.Robots.FirstOrDefault(r=>r.RobotId==SelectedRobotId);
                if (row==null || !row.SupportsRoles || warehouseRoleSelector.SelectedIndex<0) return;
                await SendWarehouseAction("assign_role",WarehouseRoles.Codes[warehouseRoleSelector.SelectedIndex],row.AssignmentRevision);
            };
            hints.SetToolTip(applyWarehouseRoleButton,"Robot rảnh áp dụng ngay; robot có chuyến hoàn tất giao/dỡ hàng rồi mới đổi. Chọn lại vai trò hiện tại để xóa yêu cầu đang chờ.");
        }
        private void RenderRoleEditor()
        {
            if (warehouseRoleSelector==null || factoryRoleBinding) return;
            BindFactoryRoles(IsFactoryLayout);
            if(IsFactoryLayout) { RenderFactoryRoleEditor(); return; }
            bool regular=loadedLayout!=null && loadedLayout.LayoutId=="regular";
            warehouseRoleToolbar.Visible=regular;
            var row=warehouseSnapshot==null ? null : warehouseSnapshot.Robots.FirstOrDefault(r=>r.RobotId==SelectedRobotId);
            bool supported=row!=null && row.SupportsRoles;
            string key=warehouseSnapshot==null ? null : warehouseSnapshot.SessionId+":"+SelectedRobotId+":"+(row==null ? "" : row.AssignmentRevision.ToString());
            if(roleEditorKey!=key || key==null && warehouseRoleSelector.SelectedIndex!=-1)
            {
                roleEditorKey=key;
                warehouseRoleSelector.SelectedIndex=supported ? Array.IndexOf(WarehouseRoles.Codes,row.PendingRole ?? row.Role) : -1;
            }
            bool available=regular && WarehouseFresh && fleetClient.IsRunning && supported &&
                !warehouseMutating && controlClient!=null &&
                controlClient.Snapshot.IsFresh && controlClient.Snapshot.LayoutMatches;
            warehouseRoleSelector.Enabled=available;
            string selected=warehouseRoleSelector.SelectedIndex<0 ? null : WarehouseRoles.Codes[warehouseRoleSelector.SelectedIndex];
            applyWarehouseRoleButton.Enabled=available && selected!=null && selected!=(row.PendingRole ?? row.Role);
            warehouseRoleStatus.Text=!WarehouseFresh ? "Chờ đồng bộ phân công" : !supported ? "ROS chưa hỗ trợ phân công" :
                SelectedRobotId+" · "+WarehouseRoles.Name(row.Role)+(row.PendingRole==null ? "" : " → "+WarehouseRoles.Name(row.PendingRole));
            hints.SetToolTip(warehouseRoleStatus,warehouseRoleStatus.Text+(supported && row.PendingRole!=null ? " · Áp dụng sau khi hoàn tất chuyến hiện tại và xác nhận robot dừng." : ""));
        }
        private void BuildPackingStatusPanel()
        {
            // Tóm tắt sản xuất nằm trong tab Tự động, hoàn toàn ngoài canvas map.
            packingStatusGroup = new GroupBox { Name = "packingStatusGroup", Text = "TRẠNG THÁI ĐÓNG GÓI",
                Width=280,Height=84,Margin=new Padding(0,4,0,0),Padding=new Padding(8,4,8,4),
                Font = new Font(Font,FontStyle.Bold), ForeColor = Color.FromArgb(113,82,148), BackColor = Color.White };
            var rows = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 3, RowCount = 3, Margin = Padding.Empty };
            rows.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,22));
            rows.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            rows.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,30));
            string[] names = { "Chờ đóng gói", "Đang đóng gói", "Đã đóng gói chờ xuất" };
            string[] ids = { "packingWaitingValue", "packingProcessingValue", "packingReadyValue" };
            packingCountLabels = new Label[3]; packingColorBadges = new Panel[3];
            for (int i=0;i<3;i++)
            {
                rows.RowStyles.Add(new RowStyle(SizeType.Percent,100f/3));
                packingColorBadges[i] = new Panel { Width = 10, Height = 10, Anchor = AnchorStyles.Left,
                    Margin = new Padding(2,2,2,2), BackColor = Color.Gray };
                var label = new Label { Text = names[i], Dock = DockStyle.Fill, Font = Font,
                    TextAlign = ContentAlignment.MiddleLeft, ForeColor = ForeColor, Margin = Padding.Empty };
                packingCountLabels[i] = new Label { Name = ids[i], Text = "—", Dock = DockStyle.Fill,
                    TextAlign = ContentAlignment.MiddleRight, ForeColor = Color.Gray, Margin = Padding.Empty };
                rows.Controls.Add(packingColorBadges[i],0,i); rows.Controls.Add(label,1,i); rows.Controls.Add(packingCountLabels[i],2,i);
            }
            packingStatusGroup.Controls.Add(rows); automaticOperationsPanel.Controls.Add(packingStatusGroup);
            hints.SetToolTip(packingStatusGroup,"Số hàng do ROS cung cấp. Màu xám là dữ liệu cũ; dấu — là chưa có dữ liệu.");
        }
        private async Task SendWarehouseAction(string action, string role = null, long? assignmentRevision = null)
        {
            if (IsFactoryLayout) { await SendFactoryAction(action,role,assignmentRevision); return; }
            if (warehouseMutating || !WarehouseFresh || loadedLayout == null || loadedLayout.LayoutId != "regular") return;
            var client = controlClient; var simulation = warehouseSnapshot.SessionId;
            if (client == null) return;
            warehouseMutating = true; RenderWarehouse();
            try
            {
                await client.WarehouseControlAsync(simulation, action, role, assignmentRevision);
                if (!closing) { warehousePollAt = 0; AddEvent("INFO", "Kho · " + action + " · " + client.Snapshot.RobotId); }
            }
            catch (Exception error) { if (!closing) { warehousePollAt=0; roleEditorKey=null; AddEvent("WARN", "Điều khiển kho: " + WarehouseReason(error.Message)); } }
            finally { warehouseMutating = false; if (!closing) { RenderWarehouse(); RenderControl(); } }
        }
        // Điểm rẽ nhánh profile: factory được xử lý bằng luồng sản xuất factory, regular giữ để tương thích.
        // Timer UI chỉ khởi phát một lượt hỏi nền; không chờ UDP trên luồng vẽ bản đồ.
        private void TickWarehouse()
        {
            if(IsFactoryLayout) return;
            RenderWarehouse();
            if (warehousePolling || closing || !layoutProfilesEnabled || loadedLayout == null || loadedLayout.LayoutId != "regular") return;
            var robot = fleetClient.GetRobot("robot_1"); var client = robot == null ? null : robot.Control;
            if (client == null || !client.Snapshot.IsRunning || !client.Snapshot.IsFresh || !client.Snapshot.LayoutMatches) return;
            long now = Stopwatch.GetTimestamp();
            if (warehousePollAt != 0 && (now-warehousePollAt)*1000.0/Stopwatch.Frequency < ScadaRefreshRates.InventoryMilliseconds) return;
            warehousePollAt = now; _ = PollWarehouse(client);
        }
        private void RenderWarehouse()
        {
            if(IsFactoryLayout) { RenderFactory(); return; }
            if (autoStartButton == null) return;
            bool regular = loadedLayout != null && loadedLayout.LayoutId == "regular";
            bool fresh = regular && WarehouseFresh && fleetClient.IsRunning;
            autoStateLabel.Tag = warehouseSnapshot == null ? null : warehouseSnapshot.Mode;
            autoStateLabel.Text = !regular ? "Chế độ ROS: Thủ công" : !fresh ? "Chế độ ROS: chờ đồng bộ" : "Chế độ ROS: "+ModeText(warehouseSnapshot.Mode);
            autoStateLabel.ForeColor = fresh ? Color.DarkSlateGray : WarningColor;
            bool canControl = fresh && controlClient != null && controlClient.Snapshot.IsFresh && controlClient.Snapshot.LayoutMatches;
            bool fault = warehouseSnapshot != null && warehouseSnapshot.Robots.Any(r => r.Phase == "fault");
            autoStartButton.Enabled = canControl && !EmergencyStopHeld && !warehouseMutating && (!warehouseSnapshot.Running || fault);
            autoPauseButton.Enabled = canControl && !EmergencyStopHeld && !warehouseMutating && warehouseSnapshot.Running;
            autoCancelButton.Enabled = canControl && !warehouseMutating && SelectedRobotAutomatic && !EmergencyStopHeld && warehouseSnapshot.Robots.Any(r => r.RobotId == SelectedRobotId && r.TaskId != null && r.Phase != "fault");
            RenderRoleEditor();
            RenderOperationSummary();
            mapControl.SetWarehouseInventory(regular ? warehouseSnapshot : null, fresh);
            RenderPackingStatus(regular ? warehouseSnapshot : null, fresh, regular);
            if (!fresh)
            { inventorySummary.Text = "Chưa có dữ liệu kiểm kê còn mới từ kho regular. Dữ liệu cũ không dùng để điều khiển."; return; }
            var w = warehouseSnapshot;
            int stock = w.Masks.Sum(m => CountMask(m));
            inventorySummary.Text = String.Format("Nhập kho: {0}  ·  Xuất kho: {1}  ·  Đã đóng gói: {2}  ·  Tồn kệ: {3}/32  ·  Đang chở: {4}\nChờ đóng gói: {5}  ·  Đang đóng gói: {6}  ·  Sẵn sàng xuất: {7}  ·  Phiên {8}  ·  {9}",
                w.Totals[0], w.Totals[1], w.Totals[2], stock, w.Cargo.Sum(), w.Buffers[0], w.Buffers[1], w.Buffers[2], w.SessionId.Substring(0, 8), WarehouseReason(w.Status));
            string jobs = String.Join("|", w.Robots.Select(r => r.TaskId+":"+r.Phase+":"+r.Reason+":"+r.Role+":"+r.PendingRole+":"+r.AssignmentRevision));
            if (renderedWarehouseRevision == w.Revision && renderedWarehouseJobs == jobs) return;
            renderedWarehouseRevision = w.Revision; renderedWarehouseJobs = jobs;
            inventoryList.BeginUpdate(); inventoryList.Items.Clear();
            for (int i = 0; i < 8; i++) inventoryList.Items.Add(new ListViewItem(new[] { WarehouseWire.Shelves[i], CountMask(w.Masks[i])+" / 4", w.ReservedIn[i].ToString(), w.ReservedOut[i].ToString(), (4-CountMask(w.Masks[i])-w.ReservedIn[i]).ToString() }));
            inventoryList.EndUpdate(); inventoryRobots.BeginUpdate(); inventoryRobots.Items.Clear();
            foreach (var r in w.Robots)
            {
                string role=WarehouseRoles.Name(r.Role);
                string state=WarehouseReason(r.Reason)+(r.PendingRole==null ? "" : " · Sau chuyến → "+WarehouseRoles.Name(r.PendingRole));
                var row = new ListViewItem(new[] { r.RobotId+" · "+role, r.TaskId == null ? "—" : r.TaskId.Substring(0, 8), PhaseText(r.Phase), r.Station ?? "—", r.Load.ToString(), state });
                row.ToolTipText = "Tác vụ " + r.TaskId + " · "+WarehouseRoles.Name(r.TaskRole)+" · chặng " + r.LegId; inventoryRobots.Items.Add(row);
            }
            inventoryRobots.EndUpdate();
        }
        private static string ModeText(string mode)
        { switch (mode) { case "manual": return "Thủ công"; case "auto": return "Đang chạy tự động"; case "pausing": return "Hoàn thành chuyến rồi dừng"; case "paused": return "Tự động đã tạm dừng"; case "manual_pending": return "Hoàn thành chuyến để chuyển tay"; default: return "Đang xác nhận dừng để tiếp quản"; } }
        private static string WarehouseReason(string reason)
        {
            if (String.IsNullOrEmpty(reason)) return "";
            if(reason.StartsWith("manual_robot_busy:"))return reason.Substring("manual_robot_busy:".Length)+" đang được điều khiển thủ công. Trả robot này về tự động trước khi tiếp quản xe khác.";
            if(reason.StartsWith("missing_roles:")) return "Chưa phân công: "+String.Join(", ",reason.Substring(14).Split(',').Select(WarehouseRoles.Name));
            if (reason.StartsWith("waiting_station:"))
            {
                var parts = reason.Split(':');
                string station = parts.Length > 1 ? parts[1] : "";
                if (station == "PACK") station = "Đóng gói";
                else if (station == "SHIP") station = "Xuất hàng";
                else if (station == "RECEIVE") station = "Nhận hàng";
                return "Chờ trạm "+station+(parts.Length > 2 ? " · "+parts[2]+" đang giữ chỗ" : "");
            }
            switch (reason)
            {
                case "assignment_revision_changed": return "Phân công đã thay đổi tại ROS; chờ cập nhật rồi chọn lại.";
                case "invalid_role": return "Vai trò không hợp lệ.";
                case "cargo_without_task": return "Robot còn hàng nhưng thiếu chuyến để đối soát.";
                case "final_pose_settling": return "Đang xác nhận vị trí và hướng sau khi dừng";
                case "final_pose_retry": return "Đang hiệu chỉnh lại vị trí/hướng phục vụ";
                case "final_pose_robot_not_ready": return "Nav2 đã kết thúc nhưng xe chưa sẵn sàng hiệu chỉnh; cần xử lý";
                case "final_pose_not_reached": return "Chưa đạt vị trí/hướng sau lượt hiệu chỉnh; cần xử lý";
                case "service_pose_lost": return "Vị trí/hướng thay đổi trong lúc lấy/giao hàng";
                case "waiting_navigation_ready": return "Chờ kết thúc chặng cũ và xác nhận dừng";
                case "operator_canceled": return "Người vận hành đã hủy; hàng vẫn được giữ";
                case "monitor_restarted": return "Monitor vừa khởi động lại; chờ đối soát và tiếp tục";
                default: return reason;
            }
        }
        private static string PhaseText(string phase)
        { switch (phase) { case "operator_hold": return "Tạm giữ nhiệm vụ"; case "idle": return "Chờ nhiệm vụ"; case "request": return "Chờ trạm"; case "travel": return "Đang di chuyển"; case "service": return "Lấy / giao hàng"; case "egress": return "Rời trạm"; case "fault": return "Chờ xử lý / tiếp tục"; default: return "Đang hủy"; } }
        private static string EventText(string kind)
        { switch (kind) { case "receive": return "Nhập kho"; case "shelf_in": return "Nhập kệ"; case "shelf_out": return "Lấy khỏi kệ"; case "pack_drop": return "Giao đóng gói"; case "packing": return "Bắt đầu đóng gói"; case "packed": return "Đóng gói hoàn tất"; case "pack_pick": return "Lấy hàng đã đóng gói"; case "export": return "Xuất kho"; case "initial": return "Tồn đầu phiên"; case "task_done": return "Hoàn thành tác vụ"; case "role_requested": return "Yêu cầu đổi vai trò"; case "role_applied": return "Đã áp dụng vai trò"; default: return kind; } }
        #endregion

    }

}
