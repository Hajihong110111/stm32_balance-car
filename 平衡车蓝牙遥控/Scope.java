package cn.feisi.pilot;

import android.content.Intent;
import android.graphics.*;
import android.net.Uri;
import android.view.View;
import android.widget.*;
import java.io.*;
import java.util.*;
import static cn.feisi.pilot.Pilot.*;

final class Scope {
    final Pilot p;
    final LinearLayout panel;
    final TextView stats;
    final Button pause,export;
    final Plot plot;
    final Stream stream=new Stream();
    boolean open,frozen;
    long drawn,renew;
    static final int SAVE=802;
    Scope(Pilot app,LinearLayout root){
        p=app; panel=p.row(true); p.add(root,panel,-1,0,1);
        panel.setVisibility(View.GONE);
        plot=new Plot();p.add(panel,plot,-1,0,1);
        LinearLayout bar=p.row(false);p.add(panel,bar,-1,42,0);
        stats=p.label("",DIM,12);p.add(bar,stats,0,-1,1);
        pause=p.button("暂停图形",GREEN,PANEL);p.add(bar,pause,86,36,0);
        pause.setOnClickListener(v->{
            frozen=!frozen;pause.setText(frozen?"继续显示":"暂停图形");
        });
        export=p.button("导出 CSV",BLUE,PANEL);p.add(bar,export,100,36,0);
        export.setOnClickListener(v->{
            if(p.drive.state!=Drive.IDLE || stream.log.isEmpty())return;
            try{
                p.startActivityForResult(new Intent(Intent.ACTION_CREATE_DOCUMENT)
                    .addCategory(Intent.CATEGORY_OPENABLE).setType("text/csv")
                    .putExtra(Intent.EXTRA_TITLE,"Pilot-"+System.currentTimeMillis()+".csv"),SAVE);
            }catch(RuntimeException ex){toast("无法打开文件选择器");}
        });
    }
    void toast(String s){Toast.makeText(p,s,Toast.LENGTH_SHORT).show();}
    void save(Uri uri){
        if(uri==null)return;
        Stream.Sample[] copy=stream.log.toArray(new Stream.Sample[0]);
        new Thread(()->{
            try{
                try(Writer out=new BufferedWriter(new OutputStreamWriter(p.getContentResolver().openOutputStream(uri),"UTF-8"))){
                    out.write(Stream.HEADER);
                    for(Stream.Sample a:copy)out.write(a.csv());
                }
                p.ui.post(()->toast("已导出 "+copy.length+" 帧"));
            }catch(Exception e){p.ui.post(()->toast("导出失败"));}
        }).start();
    }
    void toggle(){
        if(!open){
            if(p.drive.takingOver || (p.drive.state!=Drive.IDLE && p.drive.state!=Drive.RUN))return;
            if(p.terminal.open)p.terminal.hideKeyboard();
            if(p.drive.state==Drive.RUN&&!p.drive.balanceOnly)p.suspendMotion();
        }
        open=!open;panel.setVisibility(open?View.VISIBLE:View.GONE);
        p.render();
    }
    void update(long now){
        if(!open || now-drawn<80)return;
        drawn=now;
        Stream.Sample a=stream.latest;
        boolean live=a!=null && now-a.time<500;
        String state=!live?"等待数据":(a.flags&3)==2?"倒地保护":(a.flags&32)==0?"姿态无效":
            (a.flags&16)!=0?"遥控超时":(a.flags&8)!=0?"等待回中":(a.flags&3)==1?"平衡":"停机";
        stats.setText(state+" · "+stream.log.size()+" 帧 · "+(frozen?"暂停显示，仍记录":"最近 5 秒")+
            "\n杆龄 "+(!live||a.age<0?"—":a.age+" ms")+"  接收间隔 >150ms "+stream.gaps+" 次  校验错 "+stream.bad);
        export.setEnabled(p.drive.state==Drive.IDLE&&!stream.log.isEmpty());
        if(!frozen){
            plot.data.clear();
            Iterator<Stream.Sample> it=stream.log.descendingIterator();
            while(it.hasNext()){
                Stream.Sample s=it.next();
                if(now-s.time>5000)break;
                plot.data.add(s);
            }
            plot.end=now;plot.invalidate();
        }
    }
    final class Plot extends View{
        final Paint ink=new Paint(Paint.ANTI_ALIAS_FLAG);
        final ArrayList<Stream.Sample> data=new ArrayList<>();
        final String[] labels={"倾角 / 目标 °","轮速 / 目标 rpm","左 / 右 PWM %","速度积分"};
        long end;
        Plot(){super(p);}
        protected void onDraw(Canvas c){
            float h=getHeight()/4f,x=p.dp(145),width=getWidth()-x;
            ink.setTextSize(Math.min(p.dp(13),h*.34f));ink.setStrokeWidth(p.dp(1));
            for(int k=0;k<4;k++){
                float top=k*h,mid=top+h/2,scale=1;
                int from=k*2,to=k==3?7:from+2;
                ink.setColor(PANEL);c.drawRect(x,top+2,getWidth(),top+h-2,ink);
                ink.setColor(0xff395367);c.drawLine(x,mid,getWidth(),mid,ink);
                for(int j=1;j<5;j++)c.drawLine(x+width*j/5,top,x+width*j/5,top+h,ink);
                ink.setColor(INK);c.drawText(labels[k],5,mid-h*.06f,ink);
                for(Stream.Sample s:data)for(int j=from;j<to;j++)scale=Math.max(scale,Math.abs(s.v[j]));
                for(int j=from;j<to;j++){
                    ink.setColor(j==from?GREEN:BLUE);
                    if(!data.isEmpty())c.drawText(String.format(Locale.US,"%.2f",data.get(0).v[j]),
                        5+(j-from)*p.dp(70),mid+h*.35f,ink);
                    float px=0,py=0;long last=-1;
                    for(Stream.Sample s:data){
                        float xx=getWidth()-width*(end-s.time)/5000f,yy=mid-h*.42f*s.v[j]/scale;
                        if(last>=0 && last-s.time<=150)c.drawLine(px,py,xx,yy,ink);
                        px=xx;py=yy;last=s.time;
                    }
                }
            }
        }
    }
}
