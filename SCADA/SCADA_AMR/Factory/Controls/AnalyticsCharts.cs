// Biểu đồ nhẹ bằng GDI+: chỉ vẽ khi báo cáo đổi hoặc control đổi kích thước.
// Không có timer/network trong control, dùng chung bảng màu Trend cho từng robot.
using System;
using System.Drawing;
using System.Globalization;
using System.Linq;
using System.Windows.Forms;
using SCADA_AMR.Models;
namespace SCADA_AMR.Controls
{
    internal sealed class AnalyticsChart : Control
    {
        internal static readonly string[] StateNames={"Làm việc","Chờ giao thông","Chờ trạm","Rảnh","Đi/sạc","Lỗi / phục hồi","Thủ công","Chưa xác định"};
        internal static readonly Color[] StateColors={Color.FromArgb(39,153,89),Color.FromArgb(234,174,34),Color.SteelBlue,Color.Silver,Color.MediumPurple,Color.IndianRed,Color.Teal,Color.FromArgb(94,105,116)};
        internal RobotAnalytics[] Rows=new RobotAnalytics[0];
        internal string Mode="count";
        public AnalyticsChart(){DoubleBuffered=true;ResizeRedraw=true;BackColor=Color.White;Font=new Font("Segoe UI",9);}
        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);var g=e.Graphics;g.SmoothingMode=System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
            var rows=Rows??new RobotAnalytics[0];
            if(rows.Length==0){TextRenderer.DrawText(g,"Chưa có số liệu thống kê",Font,ClientRectangle,Color.SlateGray,TextFormatFlags.HorizontalCenter|TextFormatFlags.VerticalCenter);return;}
            int w=ClientSize.Width,h=ClientSize.Height;
            if(Mode=="distance")
            {
                float distancePad=8,distanceLegendHeight=26;int left=Math.Max(75,rows.Max(r=>TextRenderer.MeasureText(r.RobotId,Font).Width)+12),right=Math.Max(left+1,w-110);
                double maximum=Math.Max(.001,rows.Max(r=>r.Distance.Sum()));float distanceRowHeight=Math.Max(1,Math.Min(44,(h-distanceLegendHeight-12f)/rows.Length));
                for(int n=0;n<rows.Length;n++){
                    var r=rows[n];int y=(int)(distancePad+n*distanceRowHeight),height=Math.Max(1,(int)Math.Min(22,distanceRowHeight-6));int barY=y+Math.Max(0,((int)distanceRowHeight-height)/2);
                    TextRenderer.DrawText(g,r.RobotId,Font,new Rectangle(5,y,left-9,(int)distanceRowHeight),ForeColor,TextFormatFlags.VerticalCenter);
                    using(var bg=new SolidBrush(Color.FromArgb(227,235,242)))g.FillRectangle(bg,left,barY,right-left,height);
                    float x=left;for(int i=0;i<2;i++){float distanceWidth=(float)((right-left)*r.Distance[i]/maximum);using(var brush=new SolidBrush(i==0 ? Color.SeaGreen:Color.SteelBlue))g.FillRectangle(brush,x,barY,distanceWidth,height);x+=distanceWidth;}
                    TextRenderer.DrawText(g,(r.Distance.Sum()/1000.0).ToString("0.000")+" km",Font,new Rectangle(right+5,y,102,(int)distanceRowHeight),ForeColor,TextFormatFlags.VerticalCenter);
                }
                int legendY=Math.Max(0,h-22);using(var a=new SolidBrush(Color.SeaGreen))g.FillRectangle(a,left,legendY+4,10,10);TextRenderer.DrawText(g,"Có hàng",Font,new Point(left+15,legendY),ForeColor);
                using(var a=new SolidBrush(Color.SteelBlue))g.FillRectangle(a,left+110,legendY+4,10,10);TextRenderer.DrawText(g,"Chạy rỗng",Font,new Point(left+125,legendY),ForeColor);
                return;
            }
            if(Mode=="count")
            {
                int left=48,top=28,bottom=Math.Max(top+10,h-38);double max=Math.Max(1,rows.Max(r=>r.Counts[0]));
                using(var pen=new Pen(Color.FromArgb(223,231,237)))for(int i=0;i<=4;i++)
                {int y=bottom-(bottom-top)*i/4;g.DrawLine(pen,left,y,w-12,y);TextRenderer.DrawText(g,(max*i/4).ToString("0"),Font,new Rectangle(0,y-9,left-7,20),Color.SlateGray,TextFormatFlags.Right);}
                float step=(w-left-12f)/rows.Length;
                for(int i=0;i<rows.Length;i++)
                {
                    float bh=(float)(rows[i].Counts[0]/max*(bottom-top)),bw=Math.Min(78,step*.58f),x=left+step*i+(step-bw)/2;
                    using(var brush=new SolidBrush(WarehouseMapControl.RobotColor(rows[i].RobotId)))g.FillRectangle(brush,x,bottom-bh,bw,bh);
                    TextRenderer.DrawText(g,rows[i].Counts[0].ToString(),Font,new Rectangle((int)(left+step*i),Math.Max(0,(int)(bottom-bh-22)),(int)step,22),ForeColor,TextFormatFlags.HorizontalCenter);
                    TextRenderer.DrawText(g,rows[i].RobotId,Font,new Rectangle((int)(left+step*i),bottom+8,(int)step,25),ForeColor,TextFormatFlags.HorizontalCenter);
                }
                return;
            }
            // Tên xe và thanh dùng cùng tâm của một hàng, không dùng hai độ lệch y riêng.
            // Đo font hiện tại để chú thích và robot_id vẫn khớp khi Windows đổi DPI.
            float dpi=g.DpiY/96f,pad=8*dpi;
            var textFlags=TextFormatFlags.NoPadding|TextFormatFlags.NoPrefix|TextFormatFlags.SingleLine;
            int fontHeight=TextRenderer.MeasureText(g,"Ag",Font,Size.Empty,textFlags).Height;
            int legendCellWidth=StateNames.Max(name=>TextRenderer.MeasureText(g,name,Font,Size.Empty,textFlags).Width)+(int)(34*dpi);
            int legendColumns=w>=legendCellWidth*4 ? 4:2,legendRows=(StateNames.Length+legendColumns-1)/legendColumns;
            int legendLineHeight=fontHeight+(int)Math.Ceiling(6*dpi),legendHeight=legendRows*legendLineHeight;
            float available=Math.Max(1,h-legendHeight-pad*2),rowHeight=Math.Min(48*dpi,available/rows.Length);
            int labelWidth=Mode=="single" ? 0:rows.Max(r=>TextRenderer.MeasureText(g,r.RobotId,Font,Size.Empty,textFlags).Width)+(int)(12*dpi);
            float chartLeft=labelWidth+pad,width=Math.Max(1,w-chartLeft-pad);
            for(int n=0;n<rows.Length;n++)
            {
                float centerY=pad+(n+.5f)*rowHeight;
                float barHeight=Math.Max(1,Math.Min(28*dpi,rowHeight*.65f));
                int barTop=(int)Math.Round(centerY-barHeight/2),barBottom=(int)Math.Round(centerY+barHeight/2);
                int rowTop=(int)Math.Round(centerY-rowHeight/2),rowBottom=(int)Math.Round(centerY+rowHeight/2);
                var labelBounds=new Rectangle((int)(pad/2),rowTop,labelWidth,Math.Max(1,rowBottom-rowTop));
                if(Mode!="single")TextRenderer.DrawText(g,rows[n].RobotId,Font,labelBounds,ForeColor,
                    textFlags|TextFormatFlags.VerticalCenter|TextFormatFlags.PreserveGraphicsClipping);
                double sum=rows[n].Seconds.Sum();float x=chartLeft;
                if(sum<=0)
                {
                    using(var brush=new SolidBrush(Color.FromArgb(235,239,243)))g.FillRectangle(brush,x,barTop,width,Math.Max(1,barBottom-barTop));
                    continue;
                }
                for(int k=0;k<8;k++)
                {
                    float size=(float)(width*rows[n].Seconds[k]/sum);
                    using(var brush=new SolidBrush(StateColors[k]))g.FillRectangle(brush,x,barTop,size,Math.Max(1,barBottom-barTop));
                    if(size>TextRenderer.MeasureText(g,"100%",Font,Size.Empty,textFlags).Width+6*dpi && barBottom-barTop>=fontHeight)
                        TextRenderer.DrawText(g,(100*rows[n].Seconds[k]/sum).ToString("0")+"%",Font,
                            new Rectangle((int)x,barTop,(int)size,Math.Max(1,barBottom-barTop)),
                            k==1||k==3 ? Color.FromArgb(40,50,60):Color.White,
                            textFlags|TextFormatFlags.HorizontalCenter|TextFormatFlags.VerticalCenter);
                    x+=size;
                }
            }
            for(int k=0;k<StateNames.Length;k++)
            {
                int column=k%legendColumns,line=k/legendColumns;
                int x=(int)pad+column*(w-(int)(2*pad))/legendColumns,y=h-legendHeight+line*legendLineHeight;
                int swatch=Math.Max(6,(int)(10*dpi));
                using(var brush=new SolidBrush(StateColors[k]))g.FillRectangle(brush,x,y+(legendLineHeight-swatch)/2,swatch,swatch);
                TextRenderer.DrawText(g,StateNames[k],Font,new Rectangle(x+swatch+(int)(6*dpi),y,legendCellWidth-swatch,legendLineHeight),
                    ForeColor,textFlags|TextFormatFlags.VerticalCenter);
            }
        }
    }
}
