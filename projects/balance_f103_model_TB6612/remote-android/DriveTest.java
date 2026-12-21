package cn.feisi.pilot;
import java.util.Arrays;
public class DriveTest {
    static void frame(Drive d,long t,int y,int x,int on){
        byte[] b=d.packet(t);
        if(!Arrays.equals(b,new byte[]{(byte)165,0,(byte)y,(byte)x,0,(byte)d.power,(byte)on,90}))
            throw new AssertionError(Arrays.toString(b));
    }
    public static void main(String[] args){
        Drive b=new Drive();
        b.balanceOnly=true;
        assert !b.requestRemote(0) && b.arm(1);
        assert Arrays.equals(b.packet(2),new byte[]{'B',10});
        assert !b.requestRemote(3);
        b.reply("BAL start",4);
        assert b.requestRemote(5) && b.packet(6)==null;
        assert b.acceptRemote(7);
        b.x=45;
        frame(b,8,0,0,1);
        frame(b,230,0,0,1);
        frame(b,250,0,-45,1);
        assert !b.acceptRemote(255);
        b.reset(Drive.RUN,300);b.balanceOnly=true;
        assert b.requestRemote(300) && !b.acceptRemote(1800);
        b.stop(1801);
        assert !b.acceptRemote(1802) && b.packet(1803)[0]=='S';

        Stream s=new Stream();
        byte[] raw={(byte)250,-1,-1,87,-2,0,0,-10,-1,10,0,-10,-1,0,0,-2,-1,0,37,0};
        for(int i=0;i<19;i++)raw[19]^=raw[i];
        for(int i=0;i<20;i++){
            assert s.feed(Arrays.copyOfRange(raw,0,i),0).isEmpty();
            assert s.feed(Arrays.copyOfRange(raw,i,20),1).isEmpty();
        }
        assert s.log.size()==20 && s.latest.v[0]==-4.25f && s.latest.v[2]==-1 && s.latest.v[5]==-1;
        assert s.latest.csv().split(",").length==Stream.HEADER.split(",").length;
        raw[8]^=2;
        assert s.feed(raw,2).isEmpty() && s.bad==1 && s.log.size()==20;
        assert s.feed("RC READY\r\n".getBytes(),3).trim().equals("RC READY");
        Drive d=new Drive();
        assert d.arm(100);
        frame(d,100,0,0,0);
        frame(d,299,0,0,0);
        frame(d,300,0,0,1);
        d.x=90;d.y=-90;
        frame(d,330,0,0,1);
        d.reply("RC ON",350);
        frame(d,360,0,0,1);
        for(int v=-90;v<=90;v++){
            d.y=v;d.x=-v;
            int wire=d.packet(400)[2];
            assert Math.abs(wire)<=90;
            assert Integer.signum(Drive.rpm(wire))==(Math.abs(v)<=8?0:-Integer.signum(v));
            frame(d,400,wire,v,1);
        }
        assert d.holdBalance() && d.x==0 && d.y==0 && !d.resumeControl();
        frame(d,490,0,0,1);
        d.stop(510);frame(d,510,0,0,0);
        d.reply("RC ON",511);frame(d,520,0,0,0);
        d.reply("RC OFF",521);
        assert d.state==Drive.IDLE && d.arm(1000);
        frame(d,1000,0,0,0);frame(d,1200,0,0,1);
        frame(d,3000,0,0,1);
        frame(d,3001,0,0,0);d.limit(4250);
        assert d.state==Drive.UNKNOWN && !d.arm(4200);
        d.reply("BAL stop",4300);
        assert d.state==Drive.IDLE;
        assert d.arm(4500);
        frame(d,4500,0,0,0);
        frame(d,4700,0,0,1);
        d.reply("BAL start",4710);
        assert d.state==Drive.WAIT;
        d.reply("RC ON",4720);
        assert d.state==Drive.RUN && !d.locked;
        d.power=100;
        long tm=4800;
        for(int y:new int[]{0,-90,90})for(int x:new int[]{0,-90,90}){
            d.y=y;d.x=x;
            frame(d,tm,y,-x,1);
            d.y=d.x=0;
            frame(d,tm+40,0,0,1);
            tm+=80;
            assert d.state==Drive.RUN;
        }
        d.y=-90;
        for(int i=0;i<250;i++,tm+=40) frame(d,tm,-90,0,1);
        assert d.peakGap==80 && !d.needRelease;
        tm+=480;
        frame(d,tm,0,0,1);
        assert d.needRelease && d.peakGap==520;
        d.neutralWritten(false);
        frame(d,tm+40,0,0,1);
        d.y=0;
        frame(d,tm+80,0,0,1);
        d.neutralWritten(true);
        assert !d.needRelease;
        d.y=-90;
        frame(d,tm+120,-90,0,1);
        d.x=70;
        frame(d,tm+125,-90,-70,1);
        assert d.holdBalance();
        for(int i=0;i<100;i++){
            tm+=40;
            d.x=45;d.y=-80;
            frame(d,tm+125,0,0,1);
            assert d.state==Drive.RUN && d.locked;
        }
        assert d.resumeControl();
        frame(d,tm+126,0,0,1);
        d.x=-40;d.y=50;
        frame(d,tm+127,50,40,1);
        d.stop(tm+130);
        d.reply("RC OFF",tm+140);
        d.balanceOnly=true;
        assert !d.holdBalance();
        assert d.arm(5000);
        assert Arrays.equals(d.packet(5000),new byte[]{'B',10});
        assert d.packet(5060)==null;
        d.reply("RC ON",5070);
        assert d.state==Drive.WAIT;
        d.reply("BAL start",5080);
        assert d.state==Drive.RUN && d.locked && d.packet(5100)==null;
        d.stop(5200);
        assert Arrays.equals(d.packet(5200),new byte[]{'S',10});
        d.reply("BAL stop",5210);
        assert d.state==Drive.IDLE;
        for(int power=20;power<=100;power++){
            d.power=power;
            for(int y=-90;y<=90;y++){
                d.y=y;
                int speed=Drive.rpm(d.throttle());
                assert Math.abs(speed)<=25;
                assert Integer.signum(speed)==(Math.abs(y)<=8?0:-Integer.signum(y));
            }
        }
        System.out.println("Drive OK");
    }
}
