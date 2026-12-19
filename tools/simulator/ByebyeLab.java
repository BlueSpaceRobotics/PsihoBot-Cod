import org.firstinspires.ftc.teamcode.subsystems.Byebye.TurretTracker;
import javax.swing.*;
import java.awt.*;
import java.awt.event.*;
import java.awt.geom.*;
import java.awt.image.BufferedImage;
import java.io.File;
import java.util.*;
import static java.lang.Math.*;

public class ByebyeLab extends JPanel {
    static final Color BG=c(0x0b121d), CARD=c(0x131f30), LIGHT=c(0xedf5ff), DIM=c(0x9caec6),
        MINT=c(0x5de6bd), AMBER=c(0xffc46b), BLUE=c(0x70aeff), RED=c(0xff7888);
    static Color c(int rgb){return new Color(rgb);}
    static double clip(double x,double lo,double hi){return max(lo,min(hi,x));}
    static double wrap(double deg){return toDegrees(atan2(sin(toRadians(deg)),cos(toRadians(deg))));}
    static final int SIZE=144;
    static class Model {
        double x=72,y=110,h=0,tx=80,ty=32,vx,vy,omega,yaw,err,range,seen=Double.NaN;
        boolean blocked,freeze,paused;
        int id=30,delay=3;
        long tick;
        TurretTracker controller=TurretTracker.smallWindow(1);
        ArrayDeque<Double> frames=new ArrayDeque<>();
        ArrayDeque<Point2D.Double> trail=new ArrayDeque<>();
        double command(){return (controller.position()-.5)*100;}
        boolean limit(){return abs(command())>9.99;}
        void geometry(){
            range=hypot(tx-x,ty-y);
            err=wrap(toDegrees(atan2(tx-x,y-ty))-h-yaw);
        }
        void step(int right,int down,int spin){
            if(paused)return;
            double scale=36/max(1,hypot(right,down));
            vx+=.22*(scale*right-vx); vy+=.22*(scale*down-vy); omega+=.24*(spin*68-omega);
            x=clip(x+.02*vx,10,SIZE-10); y=clip(y+.02*vy,10,SIZE-10); h=wrap(h+.02*omega);
            geometry();
            frames.add(!blocked && abs(err)<=30 && range>=8 ? err : Double.NaN);
            seen=frames.size()>delay?frames.remove():Double.NaN;
            controller.update(++tick*20,!freeze && Double.isFinite(seen),seen);
            yaw+=clip(command()-yaw,-.44,.44);
            geometry();
            if(tick%4==0){trail.add(new Point2D.Double(x,y));if(trail.size()>95)trail.remove();}
        }
        String state(){
            if(paused)return "Paused";
            if(freeze)return "Tracking off";
            if(!Double.isFinite(seen))return "No tag  /  holding";
            if(abs(seen)<=.75)return "On target";
            if(limit())return "Travel limit";
            return "Tracking";
        }
    }

    Model m=new Model();
    Set<Integer> keys=new HashSet<>();
    double zoom=1,ox,oy;
    boolean drag;
    static final int W=1060,H=780;
    int px(double n){return (int)round(n*4.5);}
    ByebyeLab(){
        setPreferredSize(new Dimension(W,H));setBackground(BG);setFocusable(true);
        addFocusListener(new FocusAdapter(){public void focusLost(FocusEvent e){keys.clear();m.paused=true;}});
        addKeyListener(new KeyAdapter(){
            public void keyReleased(KeyEvent e){keys.remove(e.getKeyCode());}
            public void keyPressed(KeyEvent e){
                if(!keys.add(e.getKeyCode()))return;
                switch(e.getKeyCode()){
                    case KeyEvent.VK_SPACE:m.paused=!m.paused;break;
                    case KeyEvent.VK_R:m=new Model();break;
                    case KeyEvent.VK_T:m.freeze=!m.freeze;break;
                    case KeyEvent.VK_C:m.blocked=!m.blocked;break;
                    case KeyEvent.VK_L:m.delay=(m.delay+3)%12;m.frames.clear();break;
                    case KeyEvent.VK_1:case KeyEvent.VK_2:case KeyEvent.VK_3:case KeyEvent.VK_4:
                        int i=e.getKeyCode()-KeyEvent.VK_1;
                        m.id=30+4*i;m.tx=i%2==0?80:64;m.ty=32;m.frames.clear();break;
                }
                repaint();
            }
        });
        MouseAdapter mouse=new MouseAdapter(){
            void point(MouseEvent e){
                double a=(e.getX()-ox)/zoom-36,b=(e.getY()-oy)/zoom-88;
                if(drag){m.tx=clip(a/4.5,4,140);m.ty=clip(b/4.5,4,140);m.geometry();repaint();}
            }
            public void mousePressed(MouseEvent e){
                requestFocusInWindow();
                double a=(e.getX()-ox)/zoom,b=(e.getY()-oy)/zoom;
                drag=a>=36&&a<=684&&b>=88&&b<=736;
                if(drag)point(e);
                else if(a>=710&&a<=1028&&b>=686&&b<=736){
                    if(a<866)m.paused=!m.paused;else m=new Model();repaint();
                }
            }
            public void mouseDragged(MouseEvent e){point(e);}
            public void mouseReleased(MouseEvent e){drag=false;}
        };
        addMouseListener(mouse);addMouseMotionListener(mouse);
    }
    int key(int k){return keys.contains(k)?1:0;}
    void run(){
        new javax.swing.Timer(20,e->{
            m.step(key(68)-key(65),key(83)-key(87),key(69)-key(81));repaint();
        }).start();
    }
    Graphics2D g;
    void box(int x,int y,int w,int h,Color color){
        g.setColor(color);g.fillRoundRect(x,y,w,h,16,16);
    }
    void label(String s,int x,int y,int size,Color color){
        g.setColor(color);g.setFont(new Font("Segoe UI",size>=18?Font.BOLD:Font.PLAIN,size));
        g.drawString(s,x,y);
    }
    String fmt(String f,double n){return String.format(Locale.US,f,n);}
    void line(int x,int y,int u,int v,Color color,float width){
        g.setColor(color);g.setStroke(new BasicStroke(width));g.drawLine(x,y,u,v);
    }
    void row(String name,String value,int y){
        label(name,730,y,15,DIM);label(value,892,y,16,LIGHT);
    }
    protected void paintComponent(Graphics graphics){
        super.paintComponent(graphics);g=(Graphics2D)graphics.create();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
        zoom=min(getWidth()/(double)W,getHeight()/(double)H);ox=(getWidth()-W*zoom)/2;oy=(getHeight()-H*zoom)/2;
        g.translate(ox,oy);g.scale(zoom,zoom);
        label("ByeBye   /   Turret lab",36,49,28,LIGHT);
        label("24155     •     OFFLINE SIMULATION",735,45,15,MINT);
        label("Practice field    /    12 ft square    /    24 in grid",36,76,14,DIM);
        label("Click or drag to move the tag",488,76,14,MINT);
        Color tag=m.id<38?RED:BLUE;
        Graphics2D main=g;g=(Graphics2D)g.create(36,88,648,648);
        g.setColor(c(0x192638));g.fillRect(0,0,648,648);
        for(int i=0;i<6;i++)for(int j=0;j<6;j++){
            if((i+j)%2==0){g.setColor(c(0x1c2b40));g.fillRect(i*108,j*108,108,108);}
            line(i*108,0,i*108,648,c(0x31425a),1);
            line(0,j*108,648,j*108,c(0x31425a),1);
            line(i*108+48,j*108+54,i*108+60,j*108+54,c(0x3c5066),1);
            line(i*108+54,j*108+48,i*108+54,j*108+60,c(0x3c5066),1);
        }
        line(1,2,323,2,BLUE,5);line(325,2,647,2,RED,5);
        int x=px(m.x),y=px(m.y),u=px(m.tx),v=px(m.ty);
        for(Point2D.Double p:m.trail){g.setColor(c(0x68839f));g.fillOval(px(p.x)-2,px(p.y)-2,4,4);}
        AffineTransform t=g.getTransform();
        g.translate(x,y);g.rotate(toRadians(m.h+m.yaw));
        if(!m.blocked){
            g.setPaint(new GradientPaint(0,0,new Color(72,226,194,61),0,-650,new Color(72,226,194,6)));
            g.fillPolygon(new int[]{0,-575,575},new int[]{0,-996,-996},3);
            for(int i:new int[]{-1,1})line(0,0,i*575,-996,c(0x36726f),1);
        }
        line(0,0,0,-1000,m.blocked?DIM:MINT,2);
        g.setTransform(t);
        if(Double.isFinite(m.seen)){
            g.setStroke(new BasicStroke(1.6f,0,0,1,new float[]{6,6},0));g.setColor(tag);g.drawLine(x,y,u,v);
        }
        g.setStroke(new BasicStroke(2));g.setColor(tag);g.drawOval(u-18,v-18,36,36);
        box(u-11,v-11,22,22,tag);g.setColor(BG);g.fillRect(u-5,v-5,10,10);
        label("ID "+m.id,u>560?u-70:u+24,v+5,16,tag);
        g.translate(x,y);g.rotate(toRadians(m.h));
        box(-33,-36,66,72,LIGHT);box(-29,-32,58,64,c(0x344962));
        for(int a:new int[]{-1,1})for(int b:new int[]{-1,1}){
            box(a*32-7,b*20-14,14,28,BG);
            for(int k=-8;k<12;k+=6)line(a*32-5,b*20+k,a*32+5,b*20+k+a*b*4,DIM,2);
        }
        line(-18,-35,18,-35,AMBER,4);g.rotate(toRadians(m.yaw));
        g.setColor(BG);g.fillOval(-24,-24,48,48);g.setColor(MINT);g.drawOval(-20,-20,40,40);
        box(-7,-38,14,42,MINT);g.setColor(MINT);g.fillOval(-9,-9,18,18);
        g.dispose();g=main;
        box(710,88,318,202,CARD);
        label("CAMERA    /    "+(m.blocked?"COVERED":"60° VIEW"),730,118,14,DIM);
        label(m.state(),730,152,24,m.state().equals("On target")?MINT:AMBER);
        row("Measured error",Double.isFinite(m.seen)?fmt("%+.2f°",m.seen):"—",188);
        row("True distance",fmt("%.1f in",m.range),218);
        row("Frame delay",m.delay*20+" ms",248);
        row("Tag", (m.id<38?"Red  ":"Blue  ")+m.id,276);
        box(710,304,318,164,CARD);
        label("TURRET    /    SIMULATED ±10°",730,333,14,DIM);
        line(737,365,1001,365,DIM,3);
        for(int i=-2;i<=2;i++)line(869+i*66,358,869+i*66,372,DIM,2);
        int marker=(int)round(869+m.yaw*13.2);g.setColor(m.limit()?AMBER:MINT);g.fillOval(marker-8,357,16,16);
        row("Yaw",fmt("%+.2f°",m.yaw),405);row("Virtual command",fmt("%.4f",m.controller.position()),440);
        box(710,482,318,190,CARD);
        label("DRIVE    /    FIELD RELATIVE",730,510,14,DIM);
        String[] commands={"W A S D     Drive       Q E     Turn","C     Cover camera       T     Track","L     Cycle delay        1–4     Tags","Space     Pause         R     Reset"};
        for(int i=0;i<4;i++)label(commands[i],730,542+30*i,16,LIGHT);
        box(710,686,150,50,MINT);box(874,686,154,50,c(0x283b53));
        label(m.paused?"Resume":"Pause",750,718,18,BG);label("Reset",927,718,18,LIGHT);
        label("Model only   •   Synthetic tags and drive physics   •   No hardware commands",36,762,14,DIM);
        label(fmt("Heading  %+.1f°",m.h),736,762,15,DIM);
        g.dispose();
    }
    static void test(String file)throws Exception{
        Model a=new Model();
        for(int i=0;i<200;i++)a.step(0,0,0);
        if(!a.state().equals("On target"))throw new AssertionError(a.state());
        a.blocked=true;
        for(int i=0;i<10;i++)a.step(0,0,0);
        double hold=a.yaw;
        for(int i=0;i<30;i++)a.step(1,0,0);
        if(a.x<=85||Double.isFinite(a.seen)||a.yaw!=hold)throw new AssertionError("dropout");
        a.blocked=false;a.tx=a.x-30;
        for(int i=0;i<200;i++)a.step(0,0,0);
        if(!a.limit()||a.yaw>0)throw new AssertionError("limit");
        for(int i=0;i<50;i++)a.step(0,0,1);
        if(a.h<40||Double.isFinite(a.seen))throw new AssertionError("rotation");
        a.paused=true;double old=a.x;a.step(1,0,0);
        if(old!=a.x)throw new AssertionError("pause");
        ByebyeLab lab=new ByebyeLab();lab.setSize(W,H);
        for(int i=0;i<60;i++)lab.m.step(0,0,0);
        BufferedImage im=new BufferedImage(795,585,BufferedImage.TYPE_INT_RGB);
        Graphics2D g=im.createGraphics();g.scale(.75,.75);lab.paint(g);g.dispose();
        javax.imageio.ImageIO.write(im,"png",new File(file));
        System.out.println("PASS: lock, dropout, strafe, reacquisition, limit, rotation, pause, render");
    }
    public static void main(String[] args)throws Exception{
        if(args.length>0){test(args[0]);return;}
        SwingUtilities.invokeLater(()->{
            JFrame f=new JFrame("ByeBye | Offline turret lab");
            ByebyeLab lab=new ByebyeLab();
            f.setContentPane(lab);f.pack();f.setMinimumSize(new Dimension(810,620));
            f.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);f.setLocationRelativeTo(null);
            f.setVisible(true);lab.requestFocusInWindow();lab.run();
        });
    }
}

