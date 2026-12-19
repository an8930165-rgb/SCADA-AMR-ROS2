// 17 · Thành phần đồ họa
// Các control tự vẽ: đồng hồ kim, icon, thẻ robot, đồ thị và nút báo cáo. Chỉ đảm nhiệm trình bày và tương tác giao diện.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using SCADA_AMR.Services;

namespace SCADA_AMR.Controls
{
    #region NeedleGauge · dữ liệu hoặc chức năng chuyên biệt
    // Đồng hồ vận tốc có dấu: 0 ở giữa, âm bên trái và dương bên phải.
    // Mất dữ liệu không biến thành 0: giữ mẫu cũ màu xám; chưa có mẫu thì không vẽ kim.
    internal sealed class NeedleGauge : Control
    {
        public string Title {get;set;}
        public string Unit {get;set;}
        public double FullScale {get;set;}
        public Color Accent {get;set;}
        public double? Reading {get;private set;}
        public bool ReadingFresh {get;private set;}
        public NeedleGauge()
        {
            DoubleBuffered=true;ResizeRedraw=true;BackColor=Color.FromArgb(246,249,253);
            Title="Vận tốc";Unit="m/s";FullScale=1;Accent=Color.RoyalBlue;
            AccessibleRole=AccessibleRole.Indicator;
        }
        public void SetReading(double? value,bool fresh)
        {
            if(value.HasValue && (Double.IsNaN(value.Value)||Double.IsInfinity(value.Value)))value=null;
            if(Reading==value && ReadingFresh==(fresh && value.HasValue))return;
            Reading=value;ReadingFresh=fresh && value.HasValue;
            AccessibleName=Title;AccessibleDescription=value.HasValue ? value.Value.ToString("0.000")+" "+Unit+(ReadingFresh ? "" : " · dữ liệu cũ") : "Chưa có dữ liệu";
            Invalidate();
        }
        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);var g=e.Graphics;g.SmoothingMode=SmoothingMode.AntiAlias;
            g.TextRenderingHint=System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            float dpi=DeviceDpi/96f;g.ScaleTransform(dpi,dpi);float w=Width/dpi,h=Height/dpi;
            Color ink=ReadingFresh ? Accent : Color.Gray;
            DrawText(g,Title,new RectangleF(0,0,w,20),10.5f,true,Color.FromArgb(52,70,92));
            float r=Math.Max(12,Math.Min(w*.33f,(h-85)*.78f)),cx=w/2,cy=40+r;
            using(var p=new Pen(Color.FromArgb(214,224,238),7))g.DrawArc(p,cx-r,cy-r,2*r,2*r,180,180);
            double limit=Math.Max(.001,FullScale);
            // Thang tự nới khi gặp giá trị vượt thang danh định; số đo luôn giữ nguyên.
            if(Reading.HasValue && Math.Abs(Reading.Value)>limit)limit=Math.Ceiling(Math.Abs(Reading.Value)*10)/10;
            using(var tick=new Pen(Color.SlateGray,1.2f))
            {
                for(int i=0;i<=8;i++)
                {
                    double a=(180+i*180.0/8)*Math.PI/180;float inner=r-(i%2==0 ? 9 : 5);
                    g.DrawLine(tick,cx+(float)Math.Cos(a)*inner,cy+(float)Math.Sin(a)*inner,cx+(float)Math.Cos(a)*r,cy+(float)Math.Sin(a)*r);
                    if(i%2==0)
                    {
                        double v=-limit+2*limit*i/8;
                        var bounds=new RectangleF(cx+(float)Math.Cos(a)*(r+12)-23,cy+(float)Math.Sin(a)*(r+12)-8,46,16);
                        DrawText(g,v.ToString(Math.Abs(limit)<1 ? "0.00" : "0.0"),bounds,8,false,Color.SlateGray);
                    }
                }
            }
            if(Reading.HasValue)
            {
                double angle=(180+(Reading.Value+limit)/(2*limit)*180)*Math.PI/180;
                using(var needle=new Pen(ink,2.5f))
                {needle.EndCap=LineCap.Round;if(!ReadingFresh)needle.DashStyle=DashStyle.Dash;g.DrawLine(needle,cx,cy,cx+(float)Math.Cos(angle)*(r-13),cy+(float)Math.Sin(angle)*(r-13));}
                using(var brush=new SolidBrush(ink))g.FillEllipse(brush,cx-4,cy-4,8,8);
            }
            DrawText(g,Reading.HasValue ? Reading.Value.ToString("0.000") : "—",new RectangleF(0,cy+8,w,30),18,true,ink);
            DrawText(g,Unit+(Reading.HasValue && !ReadingFresh ? " · dữ liệu cũ" : Reading.HasValue ? "" : " · chưa có dữ liệu"),new RectangleF(0,cy+39,w,17),8.5f,false,Color.SlateGray);
        }
        private static void DrawText(Graphics g,string text,RectangleF bounds,float size,bool bold,Color color)
        {
            // Graphics đã đổi sang pixel logic; dùng font pixel để không nhân DPI lần thứ hai.
            using(var font=new Font("Segoe UI",size*96/72,bold ? FontStyle.Bold : FontStyle.Regular,GraphicsUnit.Pixel))
            using(var brush=new SolidBrush(color))using(var format=new StringFormat{Alignment=StringAlignment.Center,LineAlignment=StringAlignment.Center,Trimming=StringTrimming.EllipsisCharacter,FormatFlags=StringFormatFlags.NoWrap})g.DrawString(text ?? "",font,brush,bounds,format);
        }
    }
    #endregion

    #region UiIcons · dữ liệu hoặc chức năng chuyên biệt
    internal static class UiIcons
    {
        public static Bitmap Create(string kind, Color color, int size = 24)
        {
            var image = new Bitmap(size, size);
            using (var g = Graphics.FromImage(image))
            {
                g.SmoothingMode = SmoothingMode.AntiAlias; g.ScaleTransform(size / 24f, size / 24f);
                Draw(g, kind, color);
            }
            return image;
        }
        // Khoảng trống bên phải tạo khe giữa icon và chữ; cả cụm được Button căn giữa.
        public static Bitmap CreateButtonImage(string kind, Color color)
        {
            var image=new Bitmap(25,18);
            using(var icon=Create(kind,color,18))using(var g=Graphics.FromImage(image))g.DrawImageUnscaled(icon,0,0);
            return image;
        }
        public static void Draw(Graphics g, string kind, Color color)
        {
            using (var p = new Pen(color, 1.8f))
            {
                p.StartCap = p.EndCap = LineCap.Round; p.LineJoin = LineJoin.Round;
                if(kind=="stop")
                {g.DrawPolygon(p,new[]{new Point(7,2),new Point(17,2),new Point(22,7),new Point(22,17),new Point(17,22),new Point(7,22),new Point(2,17),new Point(2,7)});using(var b=new SolidBrush(color))g.FillRectangle(b,8,8,8,8);}
                else if(kind=="excel")
                {g.DrawRectangle(p,3,2,18,20);g.DrawLine(p,7,7,17,17);g.DrawLine(p,17,7,7,17);}
                else if(kind=="up" || kind=="down")
                {int tip=kind=="up" ? 3 : 21,tail=24-tip;g.DrawLine(p,12,tip,12,tail);g.DrawLines(p,new[]{new Point(6,tip+(tip<12 ? 6 : -6)),new Point(12,tip),new Point(18,tip+(tip<12 ? 6 : -6))});}
                else if(kind=="turn_left" || kind=="turn_right")
                {bool left=kind=="turn_left";g.DrawArc(p,4,5,16,16,left ? 180 : 270,270);g.DrawLines(p,left ? new[]{new Point(1,9),new Point(4,4),new Point(9,7)} : new[]{new Point(15,7),new Point(20,4),new Point(23,9)});}
                else if (kind == "clock")
                { g.DrawEllipse(p,2,2,20,20);g.DrawLine(p,12,5,12,12);g.DrawLine(p,12,12,17,15); }
                else if (kind == "battery")
                { g.DrawRectangle(p, 2, 6, 18, 12); g.DrawLine(p, 22, 10, 22, 14); using(var b=new SolidBrush(color))g.FillRectangle(b,5,9,10,6); }
                else if (kind == "speed")
                { g.DrawArc(p, 2, 3, 20, 20, 180, 180); g.DrawLine(p, 12, 14, 19, 7); g.DrawLine(p, 3, 20, 21, 20); }
                else if (kind == "back")
                { g.DrawLines(p,new[]{new Point(13,4),new Point(5,12),new Point(13,20)});g.DrawLine(p,5,12,22,12); }
                else if (kind == "trend")
                { g.DrawLines(p,new[]{new Point(2,2),new Point(2,22),new Point(23,22)});g.DrawLines(p,new[]{new Point(5,18),new Point(10,10),new Point(14,15),new Point(22,4)}); }
                else if (kind == "box")
                { g.DrawRectangle(p,3,4,18,17);g.DrawLine(p,3,10,21,10);g.DrawLine(p,12,4,12,10); }
                else if (kind == "route")
                { g.DrawLines(p,new[]{new Point(3,21),new Point(9,21),new Point(9,5),new Point(21,5)});g.DrawLines(p,new[]{new Point(17,1),new Point(21,5),new Point(17,9)}); }
                else if (kind == "settings")
                { g.DrawEllipse(p,4,4,16,16);g.DrawEllipse(p,9,9,6,6);for(int i=0;i<8;i++){double a=i*System.Math.PI/4;g.DrawLine(p,12+(float)System.Math.Cos(a)*9,12+(float)System.Math.Sin(a)*9,12+(float)System.Math.Cos(a)*11,12+(float)System.Math.Sin(a)*11);} }
                else
                { g.DrawRectangle(p,3,6,18,13);g.DrawLine(p,12,2,12,6);g.DrawEllipse(p,7,10,2,2);g.DrawEllipse(p,15,10,2,2);g.DrawLine(p,9,16,15,16);g.DrawLine(p,7,22,17,22); }
            }
        }
    }
    #endregion

    #region RobotDataCard · dữ liệu hoặc chức năng chuyên biệt
    // Control chỉ hiển thị ảnh chụp; nhấp thẻ mở chi tiết, không gửi lệnh di chuyển.
    internal sealed class RobotDataCard : Control
    {
        internal string RobotId, RoleText="Chưa phân công", StateText="Chưa có dữ liệu", TargetText="—", CargoText="Chưa xác minh hàng";
        internal string VelocityText="—", BatteryText="—", QualityText="Chưa có dữ liệu";
        internal double? BatteryPercent;
        internal Color RobotColor=Color.RoyalBlue;
        internal bool Fresh, SourceVelocityFresh, SourceBatteryFresh;
        public RobotDataCard()
        {
            SetStyle(ControlStyles.AllPaintingInWmPaint|ControlStyles.OptimizedDoubleBuffer|ControlStyles.UserPaint|ControlStyles.Selectable|ControlStyles.ResizeRedraw,true);
            BackColor=Color.White; Cursor=Cursors.Hand; TabStop=true; Margin=new Padding(8); MinimumSize=Size.Empty;
            AccessibleRole=AccessibleRole.PushButton;
        }
        protected override void OnKeyDown(KeyEventArgs e)
        { if(e.KeyCode==Keys.Enter || e.KeyCode==Keys.Space){OnClick(EventArgs.Empty);e.Handled=true;}base.OnKeyDown(e); }
        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);var g=e.Graphics;g.SmoothingMode=SmoothingMode.AntiAlias;g.TextRenderingHint=System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            // Kích thước logic giúp icon và chữ giữ tỷ lệ khi Windows dùng DPI 125/150%.
            float scale=DeviceDpi/96f;g.ScaleTransform(scale,scale);float w=Width/scale,h=Height/scale;
            using(var pen=new Pen(Focused ? RobotColor : Color.FromArgb(218,228,239),Focused ? 2 : 1))g.DrawRectangle(pen,1,1,w-3,h-3);
            using(var pen=new Pen(RobotColor,3))g.DrawLine(pen,15,3,w-15,3);
            DrawIcon(g,"robot",20,21,RobotColor);Write(g,RobotId,59,16,w-75,32,16,true,Color.FromArgb(27,48,76));
            Write(g,RoleText,20,49,w-40,20,9,false,Color.SlateGray);
            Write(g,StateText,20,73,h>=295 ? w-40 : w/2-20,24,11,true,Fresh ? Color.Teal : Color.Gray);
            using(var pen=new Pen(Color.FromArgb(228,235,243)))g.DrawLine(pen,20,103,w-20,103);
            DrawIcon(g,"speed",20,114,Color.RoyalBlue);Write(g,SourceVelocityFresh ? "Vận tốc" : "Vận tốc · cũ/thiếu",51,117,w/2-55,22,9,false,Color.SlateGray);
            DrawIcon(g,"battery",w/2+6,114,Color.SeaGreen);Write(g,SourceBatteryFresh ? "Pin" : "Pin · cũ/thiếu",w/2+37,117,w/2-50,22,9,false,Color.SlateGray);
            Write(g,VelocityText,20,140,w/2-26,30,18,true,SourceVelocityFresh ? Color.FromArgb(27,48,76) : Color.Gray);
            Write(g,BatteryText,w/2+6,140,w/2-26,30,18,true,SourceBatteryFresh ? Color.SeaGreen : Color.Gray);
            if(BatteryPercent.HasValue)
            { float bw=w/2-30;using(var b=new SolidBrush(Color.FromArgb(230,237,244)))g.FillRectangle(b,w/2+6,176,bw,5);using(var b=new SolidBrush(SourceBatteryFresh ? Color.SeaGreen : Color.Gray))g.FillRectangle(b,w/2+6,176,(float)(bw*BatteryPercent.Value/100),5); }
            DrawIcon(g,"route",20,190,RobotColor);Write(g,TargetText,51,190,w-70,27,11,true,Color.FromArgb(27,48,76));
            if(h>=295)Write(g,CargoText,20,228,w-40,20,9,false,Color.SlateGray);
            else Write(g,CargoText,w/2,77,w/2-20,20,8,false,Color.SlateGray);
            Write(g,QualityText,20,h-27,w-160,21,9,false,Fresh ? Color.Teal : Color.Gray);
            Write(g,"Xem chi tiết  →",w-144,h-28,127,23,10,true,Color.RoyalBlue);
        }
        private void DrawIcon(Graphics g,string kind,float x,float y,Color color)
        {var saved=g.Save();g.TranslateTransform(x,y);UiIcons.Draw(g,kind,color);g.Restore(saved);}
        private void Write(Graphics g,string value,float x,float y,float w,float h,float n,bool bold,Color color)
        { // Cỡ chữ dùng pixel logic 96 DPI: Graphics đã scale theo DeviceDpi, tránh phóng chữ lần hai.
            using(var f=new Font("Segoe UI",n*96f/72f,bold ? FontStyle.Bold : FontStyle.Regular,GraphicsUnit.Pixel))using(var brush=new SolidBrush(color))using(var format=new StringFormat{Trimming=StringTrimming.EllipsisCharacter,FormatFlags=StringFormatFlags.NoWrap})g.DrawString(value ?? "—",f,brush,new RectangleF(x,y,Math.Max(1,w),h),format); }
    }
    #endregion

    #region RobotTrendChart · dữ liệu hoặc chức năng chuyên biệt
    // Biểu đồ đọc mẫu đã lưu; không nội suy qua chỗ mất gói, nguồn cũ hoặc phiên bridge mới.
    internal sealed class RobotTrendChart : Control
    {
        internal string Metric="linear",Title="Vận tốc thẳng v",Unit="m/s";
        internal Dictionary<string,RobotTrendSample[]> Samples=new Dictionary<string,RobotTrendSample[]>();
        internal HashSet<string> Selected=new HashSet<string>();
        internal double EndAt,WindowSeconds=120,MaxGapSeconds=2.5;
        public RobotTrendChart(){DoubleBuffered=true;ResizeRedraw=true;BackColor=Color.White;MinimumSize=new Size(260,200);}
        private double? Value(RobotTrendSample s){return Metric=="battery" ? s.Battery : Metric=="angular" ? s.Angular : s.Linear;}
        private string FormatTimeOffset(double offsetSeconds)
        {
            if(WindowSeconds<=600)return "−"+offsetSeconds.ToString("0")+" s";
            int totalMinutes=(int)Math.Round(offsetSeconds/60.0);
            if(totalMinutes<60)return "−"+totalMinutes+" phút";
            int h=totalMinutes/60,m=totalMinutes%60;
            return m==0 ? "−"+h+" giờ" : "−"+h+"g"+m.ToString("00")+"p";
        }
        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);var g=e.Graphics;g.SmoothingMode=SmoothingMode.AntiAlias;
            float dpi=DeviceDpi/96f;g.ScaleTransform(dpi,dpi);float w=Width/dpi,h=Height/dpi;
            using(var border=new Pen(Color.FromArgb(218,228,239)))g.DrawRectangle(border,1,1,w-3,h-3);
            using(var f=new Font("Segoe UI",12,FontStyle.Bold))using(var b=new SolidBrush(Color.FromArgb(27,48,76)))g.DrawString(Title,f,b,18,15);
            using(var f=new Font("Segoe UI",9))g.DrawString(Unit,f,Brushes.SlateGray,18,47);
            var plot=new RectangleF(64,77,Math.Max(10,w-91),Math.Max(20,h-129));
            double low=0,high=Metric=="battery" ? 100 : Metric=="angular" ? .6 : .4;
            if(Metric=="angular")low=-high;
            foreach(var id in Selected)
            {RobotTrendSample[] values;if(!Samples.TryGetValue(id,out values))continue;foreach(var s in values){var v=Value(s);if(!v.HasValue || s.At<EndAt-WindowSeconds || s.At>EndAt)continue;if(Metric!="battery"){high=Math.Max(high,Math.Abs(v.Value)*1.1);if(v<0)low=Math.Min(low,-Math.Abs(v.Value)*1.1);}}}
            if(Metric=="angular")low=-high;
            using(var f=new Font("Segoe UI",8.5f))using(var p=new Pen(Color.FromArgb(226,234,243)))
            {
                for(int i=0;i<5;i++)
                {float y=plot.Top+plot.Height*i/4;g.DrawLine(p,plot.Left,y,plot.Right,y);double v=high-(high-low)*i/4;g.DrawString(v.ToString(Metric=="battery" ? "0" : "0.00",CultureInfo.CurrentCulture),f,Brushes.SlateGray,7,y-8);}
                for(int i=0;i<5;i++){float x=plot.Left+plot.Width*i/4;string s=i==4 ? "Hiện tại" : FormatTimeOffset(WindowSeconds*(1-i/4.0));var sz=g.MeasureString(s,f);float tx=i==4 ? plot.Right-sz.Width : i==0 ? Math.Max(4,x-sz.Width/2) : x-sz.Width/2;g.DrawString(s,f,Brushes.SlateGray,Math.Min(w-sz.Width-4,tx),plot.Bottom+14);}
            }
            if(Metric=="battery")
            {float y=plot.Bottom-(float)((20-low)/(high-low)*plot.Height);using(var p=new Pen(Color.IndianRed,1.4f)){p.DashStyle=DashStyle.Dash;g.DrawLine(p,plot.Left,y,plot.Right,y);}using(var f=new Font("Segoe UI",8))g.DrawString("Pin thấp 20%",f,Brushes.IndianRed,plot.Left+7,y-18);}
            int count=0;
            var saved=g.Save();g.SetClip(plot);
            foreach(var id in Selected.OrderBy(v=>v))
            {
                RobotTrendSample[] values;if(!Samples.TryGetValue(id,out values))continue;
                using(var pen=new Pen(WarehouseMapControl.RobotColor(id),2))using(var brush=new SolidBrush(pen.Color))
                {
                    RobotTrendSample previous=null;PointF last=new PointF();
                    foreach(var s in values)
                    {
                        var value=Value(s);
                        if(s.At<EndAt-WindowSeconds || s.At>EndAt || !value.HasValue){previous=null;continue;}
                        var point=new PointF(plot.Left+(float)((s.At-EndAt+WindowSeconds)/WindowSeconds*plot.Width),plot.Bottom-(float)((value.Value-low)/(high-low)*plot.Height));
                        if(previous!=null && previous.Epoch==s.Epoch && s.At-previous.At<=MaxGapSeconds)g.DrawLine(pen,last,point);
                        else g.FillEllipse(brush,point.X-2,point.Y-2,4,4);
                        previous=s;last=point;count++;
                    }
                    if(previous!=null)g.FillEllipse(brush,last.X-3,last.Y-3,6,6);
                }
            }
            g.Restore(saved);
            if(count==0)using(var f=new Font("Segoe UI",11))g.DrawString("Chưa có mẫu hợp lệ trong cửa sổ này",f,Brushes.SlateGray,plot.Left+15,plot.Top+35);
        }
    }
    #endregion

    #region RoundBackButton · dữ liệu hoặc chức năng chuyên biệt
    public sealed class RoundBackButton:Button
    {
        private Size regionSize;
        public RoundBackButton(){Text="";Size=new Size(38,38);FlatStyle=FlatStyle.Flat;FlatAppearance.BorderSize=0;BackColor=Color.FromArgb(234,242,250);AccessibleName="Quay lại danh sách robot";}
        protected override void OnSizeChanged(EventArgs e){base.OnSizeChanged(e);if(ClientSize==regionSize || Width<2 || Height<2)return;regionSize=ClientSize;using(var p=new GraphicsPath()){p.AddEllipse(ClientRectangle);var previous=Region;Region=new Region(p);if(previous!=null)previous.Dispose();}}
        protected override void OnPaint(PaintEventArgs e)
        {
            e.Graphics.SmoothingMode=SmoothingMode.AntiAlias;var r=new RectangleF(1,1,Width-3,Height-3);
            using(var b=new SolidBrush(BackColor))e.Graphics.FillEllipse(b,r);
            using(var edge=new Pen(Color.FromArgb(185,207,228),1.3f))e.Graphics.DrawEllipse(edge,r);
            using(var p=new Pen(Color.FromArgb(70,125,172),2.3f))
            {p.StartCap=p.EndCap=LineCap.Round;float x=Width*.32f,y=Height*.5f;e.Graphics.DrawLine(p,x,y,Width*.68f,y);e.Graphics.DrawLines(p,new[]{new PointF(Width*.47f,Height*.34f),new PointF(x,y),new PointF(Width*.47f,Height*.66f)});}
            if(Focused)ControlPaint.DrawFocusRectangle(e.Graphics,Rectangle.Inflate(ClientRectangle,-7,-7));
        }
    }
    #endregion

    #region BrightReportList · dữ liệu hoặc chức năng chuyên biệt
    public sealed class BrightReportList:ListView
    {
        private bool fitting;
        public double[] ColumnWeights {get;set;}
        public BrightReportList()
        {
            View=View.Details;FullRowSelect=true;HideSelection=false;Dock=DockStyle.Fill;
            BorderStyle=BorderStyle.FixedSingle;Font=new Font("Segoe UI",11f);OwnerDraw=true;
            var rowHeight=new ImageList{ImageSize=new Size(1,34)};SmallImageList=rowHeight;Disposed+=(s,e)=>rowHeight.Dispose();DoubleBuffered=true;
            DrawColumnHeader+=(s,e)=>{using(var b=new SolidBrush(Color.FromArgb(222,235,247)))e.Graphics.FillRectangle(b,e.Bounds);using(var f=new Font(Font,FontStyle.Bold))TextRenderer.DrawText(e.Graphics,e.Header.Text,f,e.Bounds,Color.FromArgb(35,78,118),TextFormatFlags.HorizontalCenter|TextFormatFlags.VerticalCenter|TextFormatFlags.EndEllipsis);};
            DrawItem+=(s,e)=>{if(View!=View.Details)e.DrawDefault=true;};
            DrawSubItem+=DrawReportCell;

        }
        private void DrawReportCell(object sender,DrawListViewSubItemEventArgs e)
        {
            Color bg=e.Item.Selected ? Color.FromArgb(214,233,249) : e.ItemIndex%2==0 ? Color.White : Color.FromArgb(243,248,252);
            using(var b=new SolidBrush(bg))e.Graphics.FillRectangle(b,e.Bounds);
            string heading=Columns[e.ColumnIndex].Text,text=e.SubItem.Text;
            Rectangle bounds=Rectangle.Inflate(e.Bounds,-8,-3);
            var flags=TextFormatFlags.VerticalCenter|TextFormatFlags.EndEllipsis|TextFormatFlags.SingleLine|TextFormatFlags.NoPrefix;
            if(heading=="Robot" && text.StartsWith("robot_",StringComparison.Ordinal))
            {
                int width=TextRenderer.MeasureText(text,Font).Width;
                int left=Math.Max(bounds.Left,bounds.Left+(bounds.Width-width-16)/2);
                using(var dot=new SolidBrush(WarehouseMapControl.RobotColor(text)))e.Graphics.FillEllipse(dot,left,bounds.Top+(bounds.Height-9)/2,9,9);
                TextRenderer.DrawText(e.Graphics,text,Font,new Rectangle(left+15,bounds.Top,Math.Max(1,bounds.Right-left-15),bounds.Height),Color.FromArgb(40,68,94),flags|TextFormatFlags.Left);
            }
            else if(heading=="Mức độ" || heading=="Kết quả")
            {
                Color fill=Color.FromArgb(229,238,248),ink=Color.FromArgb(36,91,155);
                if(text.Contains("Hoàn thành")||text=="Được phép đi tiếp"||text=="Đã di chuyển trở lại"||text=="Đã kết thúc lượt chờ"){fill=Color.FromArgb(224,243,227);ink=Color.FromArgb(35,115,59);}
                else if(text.Contains("Lỗi") || text=="Lỗi" || text.Contains("bại") || text.Contains("từ chối")||text=="Gián đoạn dữ liệu"||text=="Lượt chờ bị ngắt"||text=="Dừng do lỗi điều hướng"){fill=Color.FromArgb(255,229,229);ink=Color.Firebrick;}
                else if(text=="Cảnh báo" || text.Contains("Tạm dừng") || text.Contains("Chưa xác định")||text=="Đang chờ giao thông"||text=="Đã đổi đích"||text=="Chuyển sang phục hồi"){fill=Color.FromArgb(255,241,210);ink=Color.FromArgb(151,93,8);}
                else if(text.Contains("hủy")){fill=Color.FromArgb(234,236,239);ink=Color.DimGray;}
                int width=Math.Min(bounds.Width,TextRenderer.MeasureText(text,Font).Width+16);
                var rect=new Rectangle(bounds.Left+(bounds.Width-width)/2,bounds.Top+1,width,Math.Max(1,bounds.Height-2));
                using(var brush=new SolidBrush(fill))e.Graphics.FillRectangle(brush,rect);
                TextRenderer.DrawText(e.Graphics,text,Font,rect,ink,flags|TextFormatFlags.HorizontalCenter);
            }
            else TextRenderer.DrawText(e.Graphics,text,Font,bounds,e.Item.ForeColor,flags|(heading=="Nội dung" ? TextFormatFlags.Left : TextFormatFlags.HorizontalCenter));
            using(var pen=new Pen(Color.FromArgb(222,232,242)))
            {e.Graphics.DrawLine(pen,e.Bounds.Right-1,e.Bounds.Top,e.Bounds.Right-1,e.Bounds.Bottom);e.Graphics.DrawLine(pen,e.Bounds.Left,e.Bounds.Bottom-1,e.Bounds.Right,e.Bounds.Bottom-1);}
        }
        public void FitColumns(int wideColumn)
        {
            if(fitting || Columns.Count==0)return;fitting=true;
            try {
                int total=Math.Max(100,ClientSize.Width-22);
                double[] weights=Columns.Count==6 ? new[]{.32,.10,.10,.10,.15,.23} : Columns.Count==7 ? new[]{.05,.10,.28,.15,.15,.12,.15} : Columns.Count==4 ? new[]{.18,.13,.13,.56} : Enumerable.Repeat(1.0/Columns.Count,Columns.Count).ToArray();
                if(ColumnWeights!=null && ColumnWeights.Length==Columns.Count)weights=ColumnWeights;
                for(int i=0;i<Columns.Count;i++){int width=Math.Max(40,(int)(total*weights[i]));if(Columns[i].Width!=width)Columns[i].Width=width;}
            } finally {fitting=false;}
        }
    }
    #endregion

}
