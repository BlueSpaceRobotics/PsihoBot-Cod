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
    static class Flight {
        static final double G=386.09, START=14.5, GOAL=59.55;
        final double x,y,dx,dy,vz,duration,crossing,miss;
        final boolean open;
        double age;
        Flight(Model m,double speed,double angle){
            x=m.x;y=m.y;open=m.high(m.cell);
            double dir=toRadians(m.h+m.yaw),horizontal=speed*cos(toRadians(angle));
            dx=horizontal*sin(dir)+m.vx;dy=-horizontal*cos(dir)+m.vy;
            vz=speed*sin(toRadians(angle));
            duration=(vz+sqrt(vz*vz+2*G*START))/G;
            double disc=vz*vz-2*G*(GOAL-START);
            crossing=disc>=0?(vz+sqrt(disc))/G:Double.NaN;
            miss=hypot(x+dx*crossing-m.tx,y+dy*crossing-m.ty);
        }
        double height(double t){return START+vz*t-G*t*t/2;}
        boolean inside(){return open && miss<=6;}
    }
    static class Model {
        double x=55,y=132,h=0,tx=59.25,ty=62.58,vx,vy,omega,yaw,err,range,seen=Double.NaN;
        boolean blocked,freeze,paused;
        int id=30,delay=3,cell=0;
        // FTC SDK 12 BioBuzz cluster offsets, inches. Audience at bottom, blue at right.
        static final double[] offsets={-6.5,-2.75,2.75,6.5};
        static final int[] ids={30,34,38,42};
        static double cx(int i){return i<2?59.25:84.75;}
        static int side(int i){return i==0||i==3?-1:1;}
        static double cy(int i){return 72+side(i)*9.42;}
        boolean[] tipped={false,true};
        double pitch=30;
        Flight shot;
        String last="No shots";
        int hits,shots;
        double speed,angle,rpm,actual;
        boolean useOdo;
        // Stationary inverse ballistics. The drive velocity remains in the forward model.
        void solve(){
            double d=useOdo?hypot(tx-ox,ty-oy):range;
            double apex=Flight.GOAL+max(8,d*.15);
            double up=sqrt(2*Flight.G*(apex-Flight.START));
            double time=up/Flight.G+sqrt(2*(apex-Flight.GOAL)/Flight.G);
            double forward=d/time;
            angle=toDegrees(atan2(up,forward));
            rpm=hypot(up,forward)*60/(PI*3.78*.5);
            if(!high(cell)||d<8||(!useOdo && !Double.isFinite(seen)))rpm=0;
            actual+=clip(rpm-actual,-90,65);
            speed=rpm==0?0:actual*PI*3.78*.5/60;
        }
        Flight predict(){return new Flight(this,speed,angle);}
        void fire(){
            if(!paused && shot==null && speed>0 && high(cell) && (useOdo||Double.isFinite(seen))){
                shot=predict();shots++;last="In flight";
            }
        }
        void advance(){
            if(shot==null)return;
            shot.age+=.02;
            if(shot.age>=shot.crossing || shot.age>=shot.duration){
                if(shot.inside())hits++;
                last=!shot.open?"Low CELL":!Double.isFinite(shot.miss)?"Short":shot.inside()?"Inside":"Miss";
                shot=null;
            }
        }
        int visible;
        boolean high(int i){return tipped[i/2]==(side(i)>0);}
        double tagHeight(int i){return high(i)?47.5:33;}
        void select(int i){
            speed=rpm=0;cell=i; id=ids[i];tx=cx(i);ty=cy(i);
            frames.clear();seen=Double.NaN;geometry();
        }
        double observation(){
            visible=0;
            if(blocked)return Double.NaN;

            double axisRight=0,axisForward=0;
            for(double offset:offsets){
                double dx=tx+offset*side(cell)-x,dy=y-ty;
                double r=hypot(dx,dy),a=wrap(toDegrees(atan2(dx,dy))-h-yaw);
                double elevation=toDegrees(atan2(tagHeight(cell)-14.5,r));
                if(abs(a)<=30 && abs(elevation-pitch)<=23 && r>=8){
                    visible++;
                    double bearing=toRadians(a),view=toRadians(h+yaw);
                    axisRight+=r*sin(bearing)-offset*side(cell)*cos(view);
                    axisForward+=r*cos(bearing)-offset*side(cell)*sin(view);
                }
            }
            // Correct visible tag offsets back to the CELL axis using ideal simulated geometry.
            return visible==0?Double.NaN:toDegrees(atan2(axisRight,axisForward));
        }
        long tick;
        TurretTracker controller=new TurretTracker(0,.5,1,1);
        double ox=x,oy=y,oh=h,podX,podY;
        boolean drift=true;
        int sweep;
        void rebase(){ox=x;oy=y;oh=h;podX=podY=0;}
        void pods(double dx,double dy,double dh){
            double mid=toRadians(h-dh/2),rad=toRadians(dh);
            double forward=dx*sin(mid)-dy*cos(mid),left=-dx*cos(mid)-dy*sin(mid);
            // Orthogonal measuring wheels on the Byebye offsets, converted from clockwise yaw.
            double rawX=forward+(-6.155960203155757)*rad;
            double rawY=left-6.216929278035803*rad;
            podX+=rawX;podY+=rawY;
            double turn=dh*(drift?1.004:1),t=toRadians(oh+turn/2);
            double f=rawX*(drift?.991:1)+6.155960203155757*toRadians(turn);
            double l=rawY*(drift?1.013:1)+6.216929278035803*toRadians(turn);
            ox+=f*sin(t)-l*cos(t);oy-=f*cos(t)+l*sin(t);oh=wrap(oh+turn);
        }
        ArrayDeque<Double> frames=new ArrayDeque<>();
        ArrayDeque<Point2D.Double> trail=new ArrayDeque<>();
        double command(){return (controller.position()-.5)*300;}
        boolean limit(){return abs(command())>149.99;}
        void geometry(){
            range=hypot(tx-x,ty-y);
            err=wrap(toDegrees(atan2(tx-x,y-ty))-h-yaw);
        }
        void step(int right,int down,int spin){
            if(paused)return;
            advance();
            double scale=36/max(1,hypot(right,down));
            vx+=.22*(scale*right-vx); vy+=.22*(scale*down-vy); omega+=.24*(spin*68-omega);
            double x0=x,y0=y;
            x=clip(x+.02*vx,10,SIZE-10); y=clip(y+.02*vy,10,SIZE-10); h=wrap(h+.02*omega);
            pods(x-x0,y-y0,.02*omega);
            geometry();
            frames.add(observation());
            seen=frames.size()>delay?frames.remove():Double.NaN;
            // Normalize the old 100 degree/unit gain for a 300 degree/unit model.
            controller.update(++tick*20,!freeze && (sweep!=0 || Double.isFinite(seen)),
                    sweep!=0?sweep*12:(abs(seen)<=.75?0:copySign(max(.76,abs(seen)/3),seen)));
            yaw+=clip(command()-yaw,-.9,.9);
            geometry();solve();
            if(tick%4==0){trail.add(new Point2D.Double(x,y));if(trail.size()>95)trail.remove();}
        }
        String state(){
            if(paused)return "Paused";
            if(sweep!=0 && !freeze)return "Manual sweep";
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
    static final int W=1390,H=780;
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
                    case KeyEvent.VK_F:m.fire();break;
                    case KeyEvent.VK_V:m.useOdo=!m.useOdo;break;
                    case KeyEvent.VK_O:m.rebase();break;
                    case KeyEvent.VK_G:m.drift=!m.drift;break;
                    case KeyEvent.VK_H:m.tipped[m.cell/2]=!m.tipped[m.cell/2];m.frames.clear();m.seen=Double.NaN;break;
                    case KeyEvent.VK_OPEN_BRACKET:m.pitch=max(0,m.pitch-2);break;
                    case KeyEvent.VK_CLOSE_BRACKET:m.pitch=min(80,m.pitch+2);break;
                    case KeyEvent.VK_R:m=new Model();break;
                    case KeyEvent.VK_T:m.freeze=!m.freeze;break;
                    case KeyEvent.VK_C:m.blocked=!m.blocked;break;
                    case KeyEvent.VK_L:m.delay=(m.delay+3)%12;m.frames.clear();break;
                    case KeyEvent.VK_1:case KeyEvent.VK_2:case KeyEvent.VK_3:case KeyEvent.VK_4:
                        int i=e.getKeyCode()-KeyEvent.VK_1;
                        m.select(i);break;
                }
                repaint();
            }
        });
        MouseAdapter mouse=new MouseAdapter(){
            void point(MouseEvent e){
                double a=(e.getX()-ox)/zoom-36,b=(e.getY()-oy)/zoom-88;
                if(drag){for(int i=0;i<4;i++)if(hypot(a-px(Model.cx(i)),b-px(Model.cy(i)))<43)m.select(i);
                    repaint();}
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
            m.sweep=key(88)-key(90);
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
        label("BIOBUZZ    /    HIVE practice    /    Audience below",36,76,14,DIM);
        label("Click a CELL to select it",488,76,14,MINT);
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
        line(2,0,2,648,RED,5);line(646,0,646,648,BLUE,5);
        box(px(72-24.73),px(72-19.475),px(49.46),px(38.95),c(0x0e1726));
        for(int i=0;i<4;i++){
            int a=px(Model.cx(i)),b=px(Model.cy(i));
            Color hue=i<2?RED:BLUE;
            box(a-46,b-32,92,64,m.high(i)?hue:c(0x435268));
            box(a-43,b-29,86,58,CARD);
            label(m.high(i)?"OPEN":"LOW",a-19,b-9,13,hue);
            for(double off:Model.offsets){
                int z=a+px(off*Model.side(i));
                g.setColor(LIGHT);g.fillRect(z-7,b,14,14);g.setColor(BG);g.fillRect(z-5,b+2,10,10);
                g.setColor(hue);g.fillRect(z-2,b+5,4,4);
            }
            label(Model.ids[i]+"-"+(Model.ids[i]+3),a-18,b+27,11,LIGHT);
        }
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
        g.setStroke(new BasicStroke(3));g.setColor(MINT);g.drawRoundRect(u-48,v-34,96,68,15,15);
        g.translate(px(m.ox),px(m.oy));g.rotate(toRadians(m.oh));
        g.setColor(AMBER);g.setStroke(new BasicStroke(2,0,0,1,new float[]{5,5},0));g.drawRect(-41,-41,82,82);
        g.setTransform(t);
        g.translate(x,y);g.rotate(toRadians(m.h));
        box(-33,-36,66,72,LIGHT);box(-29,-32,58,64,c(0x344962));
        for(int a:new int[]{-1,1})for(int b:new int[]{-1,1}){
            box(a*32-7,b*20-14,14,28,BG);
            for(int k=-8;k<12;k+=6)line(a*32-5,b*20+k,a*32+5,b*20+k+a*b*4,DIM,2);
        }
        line(-18,-35,18,-35,AMBER,4);g.rotate(toRadians(m.yaw));
        g.setColor(BG);g.fillOval(-24,-24,48,48);g.setColor(MINT);g.drawOval(-20,-20,40,40);
        box(-7,-38,14,42,MINT);g.setColor(MINT);g.fillOval(-9,-9,18,18);
        Flight arc=m.shot==null?m.predict():m.shot;
        if(m.speed>0 || m.shot!=null){
            double end=Double.isFinite(arc.crossing)?arc.crossing:arc.duration;
            for(double f=0;f<=1;f+=.04){
                g.setColor(AMBER);g.fillOval(px(arc.x+arc.dx*f*end)-2,px(arc.y+arc.dy*f*end)-2,4,4);
            }
            if(m.shot!=null){g.setColor(Color.YELLOW);g.fillOval(px(arc.x+arc.dx*arc.age)-7,px(arc.y+arc.dy*arc.age)-7,14,14);}
        }
        g.dispose();g=main;
        box(710,88,318,202,CARD);
        label("CAMERA    /    "+(m.blocked?"COVERED":"60° VIEW"),730,118,14,DIM);
        label(m.state(),730,152,24,m.state().equals("On target")?MINT:AMBER);
        row("Measured error",Double.isFinite(m.seen)?fmt("%+.2f°",m.seen):"—",188);
        row("True distance",fmt("%.1f in",m.range),218);
        row("Frame delay",m.delay*20+" ms",248);
        row("IDs "+m.id+"-"+(m.id+3),m.visible+"/4 in view",276);
        box(710,304,318,164,CARD);
        label("TURRET    /    SIMULATED ±150°",730,333,14,DIM);
        line(737,365,1001,365,DIM,3);
        for(int i=-2;i<=2;i++)line(869+i*66,358,869+i*66,372,DIM,2);
        int marker=(int)round(869+m.yaw*.88);g.setColor(m.limit()?AMBER:MINT);g.fillOval(marker-8,357,16,16);
        row("Yaw",fmt("%+.2f°",m.yaw),405);row("Virtual command",fmt("%.4f",m.controller.position()),440);
        box(710,482,318,190,CARD);
        label("DRIVE    /    FIELD RELATIVE",730,510,14,DIM);
        String[] commands={"W A S D     Drive       Q E     Turn","C     Cover camera       T     Track","L     Cycle delay        1–4     Tags","Space     Pause         R     Reset"};
        for(int i=0;i<4;i++)label(commands[i],730,542+30*i,16,LIGHT);
        box(710,686,150,50,MINT);box(874,686,154,50,c(0x283b53));
        label(m.paused?"Resume":"Pause",750,718,18,BG);label("Reset",927,718,18,LIGHT);
        label("Model only   •   Modeled tags and drive physics   •   No hardware commands",36,762,14,DIM);
        label(fmt("Heading  %+.1f°",m.h),736,762,15,DIM);
        box(1044,88,316,344,CARD);
        label("FLIGHT   /   SIDE VIEW",1064,118,14,DIM);
        double vs=hypot(arc.dx,arc.dy);
        double k=min(2.55,264/max(1,max(m.range,vs*arc.duration)));
        k=min(k,160/(Flight.START+arc.vz*arc.vz/(2*Flight.G)));
        line(1066,307,1338,307,DIM,1);
        int target=1066+(int)(m.range*k),top=307-(int)(Flight.GOAL*k);
        line(target-10,top,target+10,top,tag,5);
        if(m.speed>0||m.shot!=null){
            for(int i=0;i<100;i++){
                double t1=i*arc.duration/100,t2=(i+1)*arc.duration/100;
                line(1066+(int)(vs*k*t1),307-(int)(arc.height(t1)*k),1066+(int)(vs*k*t2),307-(int)(arc.height(t2)*k),AMBER,2);
            }
            if(m.shot!=null){
                g.setColor(Color.YELLOW);
                g.fillOval(1060+(int)(vs*k*arc.age),301-(int)(arc.height(arc.age)*k),12,12);
            }
        }
        label(String.format(Locale.US,"RPM   %.0f / %.0f   |   %.1f deg",m.actual,m.rpm,m.angle),1064,338,16,LIGHT);
        label("V   Range: "+(m.useOdo?"odometry":"vision (ideal)")+(m.rpm==0?"   /   inhibited":""),1064,368,15,m.rpm==0?AMBER:MINT);
        label("F   Launch     "+m.last+"    "+m.hits+"/"+m.shots,1064,404,16,LIGHT);
        box(1044,448,316,169,CARD);
        label("ODOMETRY   /   "+(m.drift?"DRIFT ON":"IDEAL"),1064,477,14,AMBER);
        label(String.format(Locale.US,"X %.1f   Y %.1f in   H %.1f deg",m.ox,m.oy,m.oh),1064,508,16,LIGHT);
        label(fmt("Position error   %.2f in",hypot(m.x-m.ox,m.y-m.oy)),1064,539,16,LIGHT);
        label("O   Rebase       G   Toggle drift",1064,580,15,DIM);
        box(1044,632,316,104,CARD);
        label("Z / X   Sweep      H   Tip HIVE",1064,662,16,LIGHT);
        label(fmt("[ / ]   Camera pitch   %.0f deg",m.pitch),1064,691,15,LIGHT);
        label("Yellow outline = estimated pose",1064,717,14,DIM);
        g.dispose();
    }
    static void test(String file)throws Exception{
        Model a=new Model();
        for(int i=0;i<4;i++){
            a.select(i);a.x=a.tx;a.y=a.ty-Model.side(i)*50;a.h=Model.side(i)<0?0:180;
            a.geometry();if(abs(a.observation())>.01||a.visible!=4)throw new AssertionError("cluster "+i);
        }
        a=new Model();
        for(int i=0;i<200;i++)a.step(0,0,0);
        if(!a.state().equals("On target"))throw new AssertionError(a.state());
        a.blocked=true;
        for(int i=0;i<10;i++)a.step(0,0,0);
        double hold=a.yaw;
        for(int i=0;i<30;i++)a.step(1,0,0);
        if(a.x<=68||Double.isFinite(a.seen)||a.yaw!=hold)throw new AssertionError("dropout");
        a.blocked=false;
        for(int i=0;i<200;i++)a.step(0,0,0);
        if(!a.state().equals("On target"))throw new AssertionError("reacquire "+a.state());
        a.sweep=-1;
        for(int i=0;i<200;i++)a.step(0,0,0);
        if(!a.limit()||a.yaw>0)throw new AssertionError("limit");
        a.sweep=0; a.blocked=true;for(int i=0;i<50;i++)a.step(0,0,1);
        if(a.h<40||Double.isFinite(a.seen))throw new AssertionError("rotation");
        a.paused=true;double old=a.x;a.step(1,0,0);
        if(old!=a.x)throw new AssertionError("pause");
        Model sky=new Model();
        for(int i=0;i<200;i++)sky.step(0,0,0);
        Flight path=sky.predict();
        if(!path.inside() || path.vz-Flight.G*path.crossing>=0)throw new AssertionError("inverse solve");
        Model bench=new Model();bench.useOdo=true;
        for(int dist:new int[]{15,36,60,84,108}){
            bench.ox=bench.x=bench.tx;bench.oy=bench.y=bench.ty+dist;
            for(int i=0;i<100;i++)bench.solve();
            if(!bench.predict().inside()||bench.rpm<=0)throw new AssertionError("range "+dist);
        }
        bench.useOdo=false;bench.solve();
        if(bench.rpm!=0)throw new AssertionError("blind vision");
        bench.useOdo=true;bench.tipped[0]=true;bench.solve();
        if(bench.rpm!=0)throw new AssertionError("low cell");
        if(abs(path.height(path.duration))>1e-6||path.height(.1)<=Flight.START)throw new AssertionError("trajectory");
        sky.fire();for(int i=0;i<100;i++)sky.advance();
        if(sky.hits!=1||sky.shots!=1||sky.shot!=null)throw new AssertionError("flight");
        Model od=new Model();od.drift=false;
        for(int i=0;i<120;i++)od.step(1,-1,1);
        if(hypot(od.x-od.ox,od.y-od.oy)>1e-6||abs(wrap(od.h-od.oh))>1e-6)throw new AssertionError("odometry");
        od.drift=true;
        for(int i=0;i<100;i++)od.step(-1,0,1);
        if(hypot(od.x-od.ox,od.y-od.oy)<.01)throw new AssertionError("slip");
        od.rebase();if(od.ox!=od.x||od.oy!=od.y)throw new AssertionError("rebase");
        ByebyeLab lab=new ByebyeLab();lab.setSize(W,H);
        for(int i=0;i<60;i++)lab.m.step(0,0,0);
        BufferedImage im=new BufferedImage(1112,624,BufferedImage.TYPE_INT_RGB);
        Graphics2D g=im.createGraphics();g.scale(.8,.8);lab.paint(g);g.dispose();
        if(im.getRGB(860,82)!=CARD.getRGB())throw new AssertionError("flight panel");
        javax.imageio.ImageIO.write(im,"png",new File(file));
        System.out.println("PASS: 5 RPM ranges, descending hit, vision loss, low cell, flight, pods, drift, rebase, 4 CELL clusters, lock, dropout, strafe, reacquisition, limit, rotation, pause, render");
    }
    public static void main(String[] args)throws Exception{
        if(args.length>0){test(args[0]);return;}
        SwingUtilities.invokeLater(()->{
            JFrame f=new JFrame("ByeBye | BIOBUZZ flight lab");
            Model sky=new Model();
        for(int i=0;i<200;i++)sky.step(0,0,0);
        Flight path=sky.predict();
        if(!path.inside() || path.vz-Flight.G*path.crossing>=0)throw new AssertionError("inverse solve");
        Model bench=new Model();bench.useOdo=true;
        for(int dist:new int[]{15,36,60,84,108}){
            bench.ox=bench.x=bench.tx;bench.oy=bench.y=bench.ty+dist;
            for(int i=0;i<100;i++)bench.solve();
            if(!bench.predict().inside()||bench.rpm<=0)throw new AssertionError("range "+dist);
        }
        bench.useOdo=false;bench.solve();
        if(bench.rpm!=0)throw new AssertionError("blind vision");
        bench.useOdo=true;bench.tipped[0]=true;bench.solve();
        if(bench.rpm!=0)throw new AssertionError("low cell");
        if(abs(path.height(path.duration))>1e-6||path.height(.1)<=Flight.START)throw new AssertionError("trajectory");
        sky.fire();for(int i=0;i<100;i++)sky.advance();
        if(sky.hits!=1||sky.shots!=1||sky.shot!=null)throw new AssertionError("flight");
        Model od=new Model();od.drift=false;
        for(int i=0;i<120;i++)od.step(1,-1,1);
        if(hypot(od.x-od.ox,od.y-od.oy)>1e-6||abs(wrap(od.h-od.oh))>1e-6)throw new AssertionError("odometry");
        od.drift=true;
        for(int i=0;i<100;i++)od.step(-1,0,1);
        if(hypot(od.x-od.ox,od.y-od.oy)<.01)throw new AssertionError("slip");
        od.rebase();if(od.ox!=od.x||od.oy!=od.y)throw new AssertionError("rebase");
        ByebyeLab lab=new ByebyeLab();
            f.setContentPane(lab);f.pack();Dimension screen=Toolkit.getDefaultToolkit().getScreenSize(); f.setSize(min(W+16,screen.width-40),min(H+40,screen.height-85));f.setMinimumSize(new Dimension(860,510));
            f.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);f.setLocationRelativeTo(null);
            f.setVisible(true);lab.requestFocusInWindow();lab.run();
        });
    }
}

