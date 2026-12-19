// 02 · Bố cục giao diện
// Mã bố cục do WinForms Designer quản lý. Các partial Form1 khác bổ sung hành vi cho cùng cửa sổ này.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System.Drawing;
using System.Windows.Forms;
using SCADA_AMR.Controls;
using SCADA_AMR.Networking;

namespace SCADA_AMR
{
    partial class Form1
    {
        #region Form1.Designer · khối chức năng
        private System.ComponentModel.IContainer components;
        private TextBox serverIpTextBox, destinationNameTextBox;
        private NumericUpDown serverPortNumeric, targetXNumeric, targetYNumeric, targetYawNumeric;
        private Button startButton, stopButton, fitMapButton, selectGoalButton, restoreControlsButton,
            sendGoalButton, cancelGoalButton, clearPreviewButton, expandMapButton,
            saveDestinationButton, updateDestinationButton, deleteDestinationButton, exportTripsButton;
        private ComboBox robotSelector, destinationComboBox;
        private Label linkValueLabel, telemetryValueLabel,
            poseStatusLabel, navReadyLabel, xValueLabel, yValueLabel, yawValueLabel, 
            movementValueLabel, navStateLabel,
            clockValueLabel, goalValueLabel, previewStatusLabel, operationStateLabel,
            operationReasonLabel, targetValueLabel, headingValueLabel,
            lastEventLabel, persistenceLabel;
        private ListView eventListView, tripListView;
        private Timer freshnessTimer;
        private WarehouseMapControl mapControl;
        private TabControl mainTabs, operationTabs;
        private TabPage automaticOperationsTab, manualOperationsTab;
        private FlowLayoutPanel operationsPanel, automaticOperationsPanel, mapOverlayTools;
        private TableLayoutPanel mapSidebarTools;
        private GroupBox operationTripGroup;
        private Label operationTripLabel;
        private int cancelButtonIndex;

        private TabPage monitorTab, dataTab, trendTab;
        private SplitContainer operationsSplit;
        private ToolTip hints;

        protected override void Dispose(bool disposing)
        {
            if (disposing) { DisposeMonitoring(); if (components != null) components.Dispose(); }
            base.Dispose(disposing);
        }
        private void InitializeComponent()
        {
            components = new System.ComponentModel.Container(); hints = new ToolTip(components) { Active = false }; // Chỉ tooltip riêng của map được hiển thị.
            freshnessTimer = new Timer(components) { Interval = ScadaRefreshRates.UiHealthMilliseconds };
            SuspendLayout(); Font = new Font("Segoe UI", 9.5F); BackColor = Color.FromArgb(242, 246, 250); ForeColor = Color.FromArgb(33, 48, 64);
            Text = "SCADA AMR | Vận hành robot kho"; Name = "Form1"; StartPosition = FormStartPosition.CenterScreen;
            ClientSize = new Size(1380, 880); MinimumSize = new Size(1140, 740); AutoScaleMode = AutoScaleMode.Dpi; KeyPreview = true;
            var root = new TableLayoutPanel { Name = "rootLayout", Dock = DockStyle.Fill, ColumnCount = 1, RowCount = 3, Padding = new Padding(10) };
            root.RowStyles.Add(new RowStyle(SizeType.Absolute, 76)); root.RowStyles.Add(new RowStyle(SizeType.Percent, 100)); root.RowStyles.Add(new RowStyle(SizeType.Absolute, 33)); Controls.Add(root);
            var header = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 4, RowCount = 2, BackColor = Color.FromArgb(24, 43, 66), Padding = new Padding(10, 4, 8, 4), Margin = new Padding(0, 0, 0, 7) };
            header.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 164)); header.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 244)); header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100)); header.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 145));
            header.RowStyles.Add(new RowStyle(SizeType.Absolute, 34)); header.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            var title = MakeLabel("SCADA AMR", "titleLabel"); title.ForeColor = Color.White; title.Font = new Font("Segoe UI", 16, FontStyle.Bold); title.Dock = DockStyle.Fill;
            robotSelector = new ComboBox { Name = "robotSelector", Dock = DockStyle.Fill, DropDownStyle = ComboBoxStyle.DropDownList, Margin = new Padding(3, 2, 12, 0), DisplayMember = "" };
            operationStateLabel = MakeLabel("Chưa kết nối điều khiển", "operationStateLabel"); operationStateLabel.Dock = DockStyle.Fill; operationStateLabel.TextAlign = ContentAlignment.MiddleLeft; operationStateLabel.ForeColor = Color.White;
            header.Controls.Add(title, 0, 0); header.Controls.Add(robotSelector, 1, 0); header.Controls.Add(operationStateLabel, 2, 0);
            var connect = MakeButton("Kết nối", "connectionSettingsButton", 133); connect.Image = UiIcons.CreateButtonImage("settings", Color.FromArgb(24, 84, 160)); connect.ImageAlign = ContentAlignment.MiddleCenter; connect.TextAlign = ContentAlignment.MiddleCenter; connect.Padding = new Padding(6, 0, 6, 0); connect.TextImageRelation = TextImageRelation.ImageBeforeText; connect.Click += (s, e) => OpenConnectionSettings(); connect.Disposed += (s,e) => connect.Image.Dispose(); header.Controls.Add(connect, 3, 0);
            var shared = new FlowLayoutPanel { Dock = DockStyle.Fill, WrapContents = false, Margin = Padding.Empty };
            linkValueLabel = HeaderStatus("UDP: chưa kết nối", "linkValueLabel", 170); telemetryValueLabel = HeaderStatus("Dữ liệu: chưa có", "telemetryValueLabel", 255);
            poseStatusLabel = HeaderStatus("Pose: chưa có", "poseStatusLabel", 180); navReadyLabel = HeaderStatus("Nav2: chưa xác minh", "navReadyLabel", 165);
            shared.Controls.AddRange(new Control[] { linkValueLabel, telemetryValueLabel, poseStatusLabel, navReadyLabel }); header.Controls.Add(shared, 0, 1); header.SetColumnSpan(shared, 4); root.Controls.Add(header, 0, 0);
            mainTabs = new TabControl { Name = "mainTabs", Dock = DockStyle.Fill, Padding = new Point(18, 6), Margin = Padding.Empty };
            monitorTab = new TabPage("Vận hành robot") { Name = "monitorTab", BackColor = Color.White, Padding = new Padding(6) };
            dataTab = new TabPage("Dữ liệu robot") { Name = "dataTab", BackColor = Color.White, Padding = new Padding(8) };
            trendTab = new TabPage("Trend") { Name = "trendTab", BackColor = Color.White, Padding = new Padding(8) };
            mainTabs.TabPages.AddRange(new[] { monitorTab, dataTab, trendTab }); root.Controls.Add(mainTabs, 0, 1);
            lastEventLabel = MakeLabel("Chưa kết nối ROS.", "lastEventLabel"); lastEventLabel.Dock = DockStyle.Fill; lastEventLabel.TextAlign = ContentAlignment.MiddleLeft; root.Controls.Add(lastEventLabel, 0, 2);
            BuildOperationsTab(); BuildDataTab(); BuildTrendTab(); BuildHistoryTab(); BuildConnectionSettings();
            startButton.Click += startButton_Click; stopButton.Click += stopButton_Click;
            freshnessTimer.Tick += freshnessTimer_Tick;
            fitMapButton.Click += fitMapButton_Click;
            selectGoalButton.Click += (s, e) => SetMapGoalSelection(mapControl.InteractionMode == MapInteractionMode.Pan);
            operationTabs.SelectedIndexChanged += OperationTabChanged;
            mapControl.PosePreviewChanged += MapPosePreviewChanged;
            mapControl.ClearPreviewRequested += (s, e) => ClearPreview(); FormClosing += Form1_FormClosing;
            KeyDown += (s, e) => { if (e.KeyCode == Keys.Escape) { ClearPreview(); SetMapGoalSelection(false); e.Handled = true; } };
            robotSelector.SelectedIndexChanged += RobotSelectionChanged;
            targetXNumeric.ValueChanged += NumericPoseChanged; targetYNumeric.ValueChanged += NumericPoseChanged; targetYawNumeric.ValueChanged += NumericPoseChanged;
            clearPreviewButton.Click += (s, e) => ClearPreview(); sendGoalButton.Click += sendGoalButton_Click;
            cancelGoalButton.Click += cancelGoalButton_Click;
            expandMapButton.Click += (s, e) => SetMapExpanded(true);
            restoreControlsButton.Click += (s, e) => SetMapExpanded(false);
            destinationComboBox.SelectedIndexChanged += DestinationSelected;
            destinationNameTextBox.TextChanged += DestinationNameChanged;
            saveDestinationButton.Click += (s, e) => SaveDestination(false); updateDestinationButton.Click += (s, e) => SaveDestination(true);
            deleteDestinationButton.Click += DeleteDestination;
            exportTripsButton.Click += ExportTrips;
            hints.SetToolTip(stopButton, "Đóng phiên SCADA. Robot tiếp tục goal Nav2 đã nhận; kết nối lại để đồng bộ.");
            hints.SetToolTip(cancelGoalButton, "Hủy chuyến của robot đang chọn. Khi chạy Auto, yêu cầu hủy tác vụ qua scheduler; các robot khác tiếp tục.");
            hints.SetToolTip(mapControl, "Cuộn để zoom. Trong tab Thủ công, bấm Chọn đích trên map rồi nhấn/kéo để đặt vị trí và hướng. Esc bỏ nháp và về dịch map.");
            hints.SetToolTip(previewStatusLabel, "ROS kiểm tra khoảng hở của đích trên map. Kết quả này chưa bảo đảm toàn tuyến; Nav2 kiểm tra lại khi gửi đích.");
            ResumeLayout(false);
        }
        private void BuildOperationsTab()
        {
            // Canvas chiếm toàn bộ Panel1; các công cụ không còn tạo hàng phía trên map.
            operationsSplit = new SplitContainer { Name="operationsSplit",Size=new Size(1300,700),
                SplitterDistance=976,Panel1MinSize=400,Panel2MinSize=310,Dock=DockStyle.Fill,
                FixedPanel=FixedPanel.Panel2,SplitterWidth=5 };
            monitorTab.Controls.Add(operationsSplit);
            mapControl = new WarehouseMapControl { Name="mapControl",Dock=DockStyle.Fill,
                Margin=Padding.Empty,ShowPath=true,ShowTrail=false,FollowRobot=false };
            operationsSplit.Panel1.Controls.Add(mapControl);
            operationSideLayout = new TableLayoutPanel { Name="operationSideLayout",Dock=DockStyle.Fill,
                ColumnCount=1,RowCount=3,Margin=Padding.Empty,Padding=new Padding(6,3,6,3),
                BackColor=Color.FromArgb(246,248,251) };
            operationSideLayout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            operationSideLayout.RowStyles.Add(new RowStyle(SizeType.Absolute,100));
            operationSideLayout.RowStyles.Add(new RowStyle(SizeType.Absolute,26));
            operationSideLayout.RowStyles.Add(new RowStyle(SizeType.Percent,100));
            operationsSplit.Panel2.Controls.Add(operationSideLayout);
            mapSidebarTools=new TableLayoutPanel {Name="mapSidebarTools",Dock=DockStyle.Fill,
                ColumnCount=1,RowCount=4,Margin=Padding.Empty};
            mapSidebarTools.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            foreach(int height in new[]{18,28,32,22})
                mapSidebarTools.RowStyles.Add(new RowStyle(SizeType.Absolute,height));
            var mapTitle=MakeLabel("BẢN ĐỒ","mapSidebarCaption");mapTitle.Dock=DockStyle.Fill;
            mapTitle.Font=new Font(Font,FontStyle.Bold);mapSidebarTools.Controls.Add(mapTitle,0,0);
            var mapActions=new FlowLayoutPanel {Name="mapSidebarActions",Dock=DockStyle.Fill,
                WrapContents=false,Margin=Padding.Empty};
            fitMapButton=MakeButton("Vừa khung","fitMapButton",136);
            expandMapButton=MakeButton("Thu gọn bảng ›","expandMapButton",136);
            mapActions.Controls.AddRange(new Control[]{fitMapButton,expandMapButton});
            mapActions.SizeChanged+=(s,e)=>FitActionRow(mapActions);
            mapSidebarTools.Controls.Add(mapActions,0,2);
            operationSideLayout.Controls.Add(mapSidebarTools,0,0);
            autoStateLabel=MakeLabel("Chế độ ROS: chờ xác nhận","autoStateLabel");
            autoStateLabel.Dock=DockStyle.Fill;autoStateLabel.TextAlign=ContentAlignment.MiddleLeft;
            operationSideLayout.Controls.Add(autoStateLabel,0,1);
            operationTabs=new TabControl {Name="operationTabs",Dock=DockStyle.Fill,
                Margin=Padding.Empty,Padding=new Point(8,4)};
            automaticOperationsTab=new TabPage("Tự động") {Name="automaticOperationsTab",Padding=new Padding(5,3,5,3),BackColor=Color.FromArgb(246,248,251)};
            manualOperationsTab=new TabPage("Thủ công") {Name="manualOperationsTab",Padding=new Padding(5,3,5,3),BackColor=Color.FromArgb(246,248,251)};
            operationTabs.TabPages.AddRange(new[]{automaticOperationsTab,manualOperationsTab});
            operationTabs.SelectedTab=manualOperationsTab;
            operationSideLayout.Controls.Add(operationTabs,0,2);
            automaticOperationsPanel=SidebarPanel("automaticOperationsPanel");
            automaticOperationsTab.Controls.Add(automaticOperationsPanel);
            operationsPanel=SidebarPanel("operationsPanel");manualOperationsTab.Controls.Add(operationsPanel);
            manualTakeoverButton=MakeButton("Tiếp quản thủ công","manualTakeoverButton",280);
            manualTakeoverButton.Height=30;manualTakeoverButton.Margin=Padding.Empty;manualTakeoverButton.Visible=false;
            operationsPanel.Controls.Add(manualTakeoverButton);
            selectGoalButton=MakeButton("Chọn đích trên map","selectGoalButton",280);
            selectGoalButton.Height=28;selectGoalButton.Margin=Padding.Empty;operationsPanel.Controls.Add(selectGoalButton);
            var savedCaption=MakeLabel("ĐÍCH ĐÃ LƯU","stationCaption");savedCaption.Size=new Size(280,16);
            savedCaption.Visible=false; // Combo đã có tên đích; nhường chỗ cho bốn nút điều khiển tay.
            operationsPanel.Controls.Add(savedCaption);
            destinationComboBox=new ComboBox {Name="destinationComboBox",Width=280,
                DropDownStyle=ComboBoxStyle.DropDownList,Margin=Padding.Empty};operationsPanel.Controls.Add(destinationComboBox);
            hints.SetToolTip(destinationComboBox,"Điểm đích đã lưu; chọn đích tùy chọn để nhập vị trí mới.");
            var pose=new TableLayoutPanel {Name="previewPoseInputs",Width=280,Height=72,
                ColumnCount=2,RowCount=3,Margin=Padding.Empty};
            pose.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,80));pose.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            targetXNumeric=PoseNumber("targetXNumeric",-10000,10000,3);
            targetYNumeric=PoseNumber("targetYNumeric",-10000,10000,3);
            targetYawNumeric=PoseNumber("targetYawNumeric",-180,180,1);
            var inputs=new[]{targetXNumeric,targetYNumeric,targetYawNumeric};
            var captions=new[]{"X (m)","Y (m)","Hướng (°)"};
            for(int i=0;i<3;i++)
            {
                pose.RowStyles.Add(new RowStyle(SizeType.Absolute,24));
                var caption=MakeLabel(captions[i],inputs[i].Name+"Caption");
                caption.Dock=DockStyle.Fill;caption.TextAlign=ContentAlignment.MiddleLeft;
                inputs[i].Margin=Padding.Empty;pose.Controls.Add(caption,0,i);pose.Controls.Add(inputs[i],1,i);
            }
            operationsPanel.Controls.Add(pose);
            previewStatusLabel=MakeLabel("Chưa chọn vị trí.","previewStatusLabel");
            previewStatusLabel.Size=new Size(280,18);operationsPanel.Controls.Add(previewStatusLabel);
            var nameCaption=MakeLabel("TÊN ĐIỂM (TÙY CHỌN)","destinationNameCaption");
            nameCaption.Size=new Size(280,16);operationsPanel.Controls.Add(nameCaption);
            destinationNameTextBox=new TextBox {Name="destinationNameTextBox",Width=280,MaxLength=64,Margin=Padding.Empty};
            operationsPanel.Controls.Add(destinationNameTextBox);
            hints.SetToolTip(destinationNameTextBox,"Để trống khi gửi đích bất kỳ. Lưu điểm có tên cần tối đa 64 byte UTF-8.");
            var savedActions=new FlowLayoutPanel {Name="destinationActions",Width=280,Height=30,WrapContents=false,Margin=Padding.Empty};
            saveDestinationButton=MakeButton("Lưu mới","saveDestinationButton",88);
            updateDestinationButton=MakeButton("Cập nhật","updateDestinationButton",88);
            deleteDestinationButton=MakeButton("Xóa","deleteDestinationButton",88);
            savedActions.Controls.AddRange(new Control[]{saveDestinationButton,updateDestinationButton,deleteDestinationButton});
            savedActions.SizeChanged+=(s,e)=>FitActionRow(savedActions);operationsPanel.Controls.Add(savedActions);
            var goalActions=new FlowLayoutPanel {Name="goalActions",Width=280,Height=32,WrapContents=false,Margin=Padding.Empty};
            sendGoalButton=MakeButton("Gửi đích","sendGoalButton",137);sendGoalButton.BackColor=Color.FromArgb(0,106,181);sendGoalButton.ForeColor=Color.White;
            clearPreviewButton=MakeButton("Bỏ nháp","clearPreviewButton",137);
            goalActions.Controls.AddRange(new Control[]{sendGoalButton,clearPreviewButton});
            goalActions.SizeChanged+=(s,e)=>FitActionRow(goalActions);operationsPanel.Controls.Add(goalActions);
            cancelGoalButton=MakeButton("Hủy điều hướng","cancelGoalButton",280);
            cancelGoalButton.Height=30;cancelGoalButton.Margin=Padding.Empty;
            cancelGoalButton.BackColor=Color.FromArgb(158,51,44);cancelGoalButton.ForeColor=Color.White;cancelGoalButton.Enabled=false;
            operationsPanel.Controls.Add(cancelGoalButton);
            operationReasonLabel=MakeLabel("Kết nối UDP để xác minh điều khiển.","operationReasonLabel");
            operationReasonLabel.Size=new Size(280,20);operationReasonLabel.ForeColor=Color.FromArgb(120,88,37);
            operationsPanel.Controls.Add(operationReasonLabel);
            // Khi ẩn bảng vẫn có cách mở lại và hủy robot đang chọn trên map.
            mapOverlayTools=new FlowLayoutPanel {Name="mapOverlayTools",Size=new Size(346,34),
                WrapContents=false,BackColor=Color.White,Anchor=AnchorStyles.Top|AnchorStyles.Right,Visible=false};
            restoreControlsButton=MakeButton("‹ Hiện điều khiển","restoreControlsButton",146);
            restoreControlsButton.Height=30;restoreControlsButton.Margin=Padding.Empty;
            mapOverlayTools.Controls.Add(restoreControlsButton);operationsSplit.Panel1.Controls.Add(mapOverlayTools);
            operationsSplit.Panel1.SizeChanged+=(s,e)=>PositionMapOverlay();
        }
        private FlowLayoutPanel SidebarPanel(string name)
        {
            var panel=new FlowLayoutPanel {Name=name,Dock=DockStyle.Fill,FlowDirection=FlowDirection.TopDown,
                WrapContents=false,AutoScroll=false,Padding=Padding.Empty,Margin=Padding.Empty};
            panel.SizeChanged+=(s,e)=>FitSidebarWidths(panel);return panel;
        }
        // Chỉ thay chiều rộng theo cột đang có; WinForms vẫn tự scale font/chiều cao theo DPI.
        private void FitSidebarWidths(FlowLayoutPanel panel)
        {
            int width=System.Math.Max(100,panel.ClientSize.Width-panel.Padding.Horizontal);
            foreach(Control child in panel.Controls)
                child.Width=System.Math.Max(80,width-child.Margin.Horizontal);
        }
        private void FitActionRow(FlowLayoutPanel panel)
        {
            int count=panel.Controls.Count;if(count==0)return;
            int width=System.Math.Max(50,(panel.ClientSize.Width-4*(count-1))/count);
            for(int i=0;i<count;i++)
            {
                var child=panel.Controls[i];child.Width=width;child.Height=System.Math.Max(22,panel.ClientSize.Height-2);
                child.Margin=new Padding(0,0,i==count-1 ? 0 : 4,0);
            }
        }
        private static Label MakeLabel(string text, string name) { return new Label { Name = name, Text = text, AutoEllipsis = true, Margin = Padding.Empty }; }
        private static Label HeaderStatus(string text, string name, int width)
        { var label = MakeLabel(text, name); label.ForeColor = Color.FromArgb(203, 221, 240); label.Size = new Size(width, 24); label.TextAlign = ContentAlignment.MiddleLeft; return label; }
        private static Button MakeButton(string text, string name, int width)
        {
            var button = new Button { Name = name, Text = text, Width = width, Height = 32, Margin = new Padding(0, 2, 6, 3), FlatStyle = FlatStyle.Flat, BackColor = Color.FromArgb(235, 241, 247) };
            button.FlatAppearance.BorderColor = Color.FromArgb(201, 214, 227); return button;
        }
        private static CheckBox MakeCheck(string text, string name, bool value)
        { return new CheckBox { Name = name, Text = text, Checked = value, AutoSize = true, Margin = new Padding(2, 9, 12, 4) }; }
        private static NumericUpDown PoseNumber(string name, decimal minimum, decimal maximum, int decimals)
        { return new NumericUpDown { Name = name, Minimum = minimum, Maximum = maximum, DecimalPlaces = decimals, Increment = decimals == 1 ? 5 : 0.05M, Dock = DockStyle.Fill, Margin = new Padding(0, 2, 0, 5) }; }
        private static void AddInput(TableLayoutPanel table, int row, string caption, Control control)
        { var title = MakeLabel(caption, control.Name + "Caption"); title.Dock = DockStyle.Fill; title.TextAlign = ContentAlignment.MiddleLeft; table.RowStyles.Add(new RowStyle(SizeType.Absolute, 30)); table.Controls.Add(title, 0, row); table.Controls.Add(control, 1, row); }
        private static Control MakeCard(string caption, string name, out Label value)
        {
            var panel = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = 2, BackColor = Color.White, Padding = new Padding(8, 3, 6, 3), Margin = new Padding(0, 0, 7, 0) };
            panel.RowStyles.Add(new RowStyle(SizeType.Absolute, 20)); panel.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            var title = MakeLabel(caption, name + "Caption"); title.Dock = DockStyle.Fill; title.Font = new Font("Segoe UI", 8, FontStyle.Bold); title.ForeColor = Color.FromArgb(89, 108, 128);
            value = MakeLabel("—", name); value.Dock = DockStyle.Fill; value.Font = new Font("Segoe UI", 10, FontStyle.Bold); panel.Controls.Add(title, 0, 0); panel.Controls.Add(value, 0, 1); return panel;
        }
        private static void AddDetail(TableLayoutPanel table, string caption, string name, out Label value, int height = 24)
        {
            int row = table.RowCount++; table.RowStyles.Add(new RowStyle(SizeType.Absolute, height));
            var title = MakeLabel(caption, name + "Caption"); title.Dock = DockStyle.Fill; title.TextAlign = ContentAlignment.MiddleLeft; title.ForeColor = Color.FromArgb(89, 108, 128);
            value = MakeLabel("—", name); value.Dock = DockStyle.Fill; value.TextAlign = ContentAlignment.MiddleLeft; value.Font = new Font("Segoe UI", 9.5F, FontStyle.Bold); table.Controls.Add(title, 0, row); table.Controls.Add(value, 1, row);
        }
        private static ListView MakeLog(string name)
        {
            var list = new ListView { Name = name, Dock = DockStyle.Fill, View = View.Details, FullRowSelect = true, HideSelection = false, GridLines = false, BorderStyle = BorderStyle.FixedSingle, Margin = Padding.Empty };
            list.Columns.Add("Thời gian", 108); list.Columns.Add("Chiều / mức", 92); list.Columns.Add("Nội dung", 700); return list;
        }
        #endregion

    }

}
