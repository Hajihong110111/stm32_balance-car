package cn.feisi.pilot;

import android.app.AlertDialog;
import android.bluetooth.BluetoothGatt;
import android.graphics.Typeface;
import android.text.*;
import android.text.style.ForegroundColorSpan;
import android.view.*;
import android.view.inputmethod.*;
import android.widget.*;
import java.text.SimpleDateFormat;
import java.util.*;
import static cn.feisi.pilot.Pilot.*;

final class Terminal {
    final Pilot app;
    final LinearLayout panel,keys;
    final EditText input;
    final TextView log;
    final ScrollView scroll;
    final Button stop,send;
    final SimpleDateFormat clock=new SimpleDateFormat("HH:mm:ss",Locale.ROOT);
    final ArrayList<String> history=new ArrayList<>();
    final ArrayDeque<byte[]> queue=new ArrayDeque<>();
    boolean open,raw,previousMode,stopPending;
    long quietUntil;
    Terminal(Pilot p,LinearLayout top,LinearLayout root){
        app=p;
        stop=p.button("S 停机",BG,RED);
        p.add(top,stop,82,40,0);
        stop.setVisibility(View.GONE);
        stop.setOnClickListener(v->{if(open)submit("S");else if(app.ready)app.halt();});
        panel=p.row(true);
        p.add(root,panel,-1,0,1);
        panel.setVisibility(View.GONE);
        scroll=new ScrollView(p);
        scroll.setBackground(p.box(0xff0f1e2a));
        log=p.label("",INK,13);
        log.setTypeface(Typeface.MONOSPACE);
        log.setGravity(Gravity.START);
        log.setTextIsSelectable(true);
        log.setPadding(p.dp(12),p.dp(7),p.dp(12),p.dp(7));
        scroll.addView(log,-1,-2);
        p.add(panel,scroll,-1,0,1);
        keys=p.row(false);
        p.add(panel,keys,-1,42,0);
        for(String cmd:new String[]{"P","I","A","C","W","B"}){
            String title=cmd+" "+("P".equals(cmd)?"直立":"I".equals(cmd)?"速度":"A".equals(cmd)?"角度":
                "C".equals(cmd)?"校准":"W".equals(cmd)?"保存":"平衡");
            Button b=key(title,cmd.equals("B")?GREEN:BLUE);
            b.setOnClickListener(v->submit(cmd));
        }
        Button filter=key("MPU 关",DIM);
        filter.setOnClickListener(v->{raw=!raw;filter.setText(raw?"MPU 开":"MPU 关");});
        key("清屏",DIM).setOnClickListener(v->log.setText(""));
        LinearLayout line=p.row(false);
        p.add(panel,line,-1,50,0);
        Button help=p.button("?",BLUE,PANEL);
        p.add(line,help,42,44,0);
        help.setOnClickListener(v->help());
        input=new EditText(p);
        input.setSingleLine(true);
        input.setInputType(InputType.TYPE_CLASS_TEXT|InputType.TYPE_TEXT_FLAG_NO_SUGGESTIONS);
        input.setImeOptions(EditorInfo.IME_FLAG_NO_EXTRACT_UI|EditorInfo.IME_ACTION_SEND);
        input.setHint("1 Kp Ki Kd   /   2 Kp Ki Kd   /   A 角度");
        input.setTextColor(INK);input.setHintTextColor(DIM);input.setTextSize(15);
        input.setBackground(p.box(PANEL));
        input.setPadding(p.dp(12),0,p.dp(8),0);
        p.add(line,input,0,44,1);
        Button recall=p.button("历史",BLUE,PANEL);
        p.add(line,recall,62,44,0);
        recall.setOnClickListener(v->{
            if(history.isEmpty()){message("本次还没有发送记录");return;}
            String[] items=history.toArray(new String[0]);
            new AlertDialog.Builder(p).setTitle("选取命令填入输入框")
                .setItems(items,(d,i)->fill(items[i])).show();
        });
        send=p.button("发送 ↵",BG,GREEN);
        p.add(line,send,86,44,0);
        send.setOnClickListener(v->submit(input.getText().toString()));
        input.setOnEditorActionListener((v,id,e)->{
            if(id==EditorInfo.IME_ACTION_SEND || (e!=null&&e.getKeyCode()==KeyEvent.KEYCODE_ENTER)){
                if(e==null || e.getAction()==KeyEvent.ACTION_DOWN && e.getRepeatCount()==0)
                    submit(input.getText().toString());
                return true;
            }
            return false;
        });
    }
    Button key(String text,int color){
        Button b=app.button(text,color,PANEL);b.setTextSize(13);
        app.add(keys,b,0,38,1);
        return b;
    }
    void fill(String s){
        input.setText(s);input.setSelection(s.length());input.requestFocus();
    }
    void help(){
        String[] items={"1 54 2 2.8","2 0.08 0.05 0","A -4.25"};
        new AlertDialog.Builder(app).setTitle("调参示例 · 点击填入，不会发送")
            .setItems(items,(d,i)->fill(items[i])).setNegativeButton("关闭",null).show();
    }
    void hideKeyboard(){
        app.getSystemService(InputMethodManager.class).hideSoftInputFromWindow(input.getWindowToken(),0);
        input.clearFocus();
    }
    void toggle(){
        if(open && app.drive.state==Drive.RUN && app.drive.balanceOnly){
            if(!app.ready || app.busy || !queue.isEmpty() || stopPending){
                message("等待蓝牙空闲再切换");return;
            }
            if(!app.drive.requestRemote(app.now()))return;
            hideKeyboard();
            app.sent=app.now();app.write(new byte[]{'J',10});app.render();return;
        }
        if(app.drive.state!=Drive.IDLE || !queue.isEmpty() || stopPending){
            message("请先停机并等待发送完成");return;
        }
        app.center();
        open=!open;
        if(open){
            previousMode=app.drive.balanceOnly;
            app.drive.balanceOnly=true;
            quietUntil=app.sent+400;
            message("终端已打开 · 自动补 LF · 参数临时生效，W 写入 Flash");
            message("1 直立环　2 速度环　A 平衡角　点 ? 填入示例");
        }else{
            hideKeyboard();
            app.drive.balanceOnly=previousMode;
            app.lastAngle=0;app.angleOK=false;app.angleHint="";
        }
        panel.setVisibility(open?View.VISIBLE:View.GONE);
        stop.setVisibility(open?View.VISIBLE:View.GONE);
        app.render();
    }
    void message(String s){append("·",s,DIM);}
    void append(String mark,String text,int color){
        boolean end=!scroll.canScrollVertically(1);
        SpannableString row=new SpannableString(clock.format(new Date())+"  "+mark+"  "+text+"\n");
        row.setSpan(new ForegroundColorSpan(DIM),0,8,0);
        row.setSpan(new ForegroundColorSpan(color),9,row.length(),0);
        if(log.length()>16000)log.setText(log.getText().subSequence(log.getText().toString().indexOf('\n',4000)+1,log.length()));
        log.append(row);
        if(end || mark.equals("↑"))scroll.post(()->scroll.scrollTo(0,log.getHeight()));
    }
    void receive(String s){
        if(open && app.drive.takingOver){
            if(s.equals("RC READY") && app.visible && !stopPending && app.drive.acceptRemote(app.now())){
                app.center();open=false;panel.setVisibility(View.GONE);
                app.send();app.render();return;
            }
            if(s.startsWith("ERR"))app.drive.takingOver=false;
        }
        if(open&&(raw||!s.startsWith("MPU OK")))
            append("↓",s,s.startsWith("ERR")||s.contains("ERROR")||s.contains("locked")?RED:GREEN);
    }
    void disconnected(String why){
        queue.clear();stopPending=false;
        if(open)append("!",why,RED);
    }
    void submit(String text){
        if(!open)return;
        if(!app.ready){message("请先连接 BLE");return;}
        final String cmd;
        try{cmd=Commands.parse(text);}catch(IllegalArgumentException ex){append("!",ex.getMessage(),RED);return;}
        if(cmd.equals("S")){
            hideKeyboard();
            app.drive.takingOver=false;stopPending=true;
            pump();return;
        }
        if(!allowed(cmd))return;
        String warn=Commands.confirm(cmd);
        if(warn==null){execute(cmd);return;}
        BluetoothGatt session=app.link;
        hideKeyboard();
        new AlertDialog.Builder(app).setTitle("确认发送 "+cmd).setMessage(warn)
            .setNegativeButton("取消",null).setPositiveButton("确认",(d,i)->{
                if(app.link==session && app.ready && open && allowed(cmd))execute(cmd);
            }).show();
    }
    boolean allowed(String cmd){
        if(app.drive.takingOver||app.busy||!queue.isEmpty()||stopPending||app.now()<quietUntil){
            message("蓝牙正在切换或发送，请稍后重试");return false;
        }
        if(app.drive.state!=Drive.IDLE && !(app.drive.state==Drive.RUN && cmd.matches("[PIA]"))){
            message("请先按 S 停机，平衡中只可查询 P / I / A");return false;
        }
        return true;
    }
    void execute(String cmd){
        hideKeyboard();
        if(input.getText().toString().trim().equalsIgnoreCase(cmd))input.setText("");
        history.remove(cmd);history.add(0,cmd);
        if(history.size()>24)history.remove(24);
        append("↑",cmd,BLUE);
        if(cmd.equals("B")){
            if(app.drive.arm(app.now())){app.send();app.render();}
            return;
        }
        Collections.addAll(queue,Commands.packets(cmd));
        if(cmd.equals("C"))quietUntil=app.now()+2200;
        app.render();pump();
    }
    void pump(){
        if(!open||!app.ready||app.busy)return;
        if(!queue.isEmpty()){
            app.sent=app.now();app.write(queue.removeFirst());
        }else if(stopPending){
            stopPending=false;
            append("↑","S",BLUE);
            app.halt();
        }else app.render();
    }
}
