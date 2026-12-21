package cn.feisi.pilot;

import android.app.*;
import android.bluetooth.*;
import android.bluetooth.le.*;
import android.os.*;
import android.view.*;
import android.widget.*;
import android.graphics.*;
import android.graphics.drawable.GradientDrawable;
import android.content.pm.PackageManager;
import java.util.*;
import android.content.Intent;

@SuppressWarnings("deprecation")
public class Pilot extends Activity {
    static final int BG=0xff09131d, PANEL=0xff142634, INK=0xffedf6fa, DIM=0xff98afbd,
        GREEN=0xff4de1bd, BLUE=0xff74b9ff, RED=0xffff6869;
    final Handler ui=new Handler(Looper.getMainLooper());
    final Drive drive=new Drive();
    BluetoothAdapter radio;
    BluetoothGatt link;
    BluetoothGattCharacteristic tx,rx;
    boolean ready,busy,visible,scanning;
    long sent,started,lastControl,lastQuery,lastAngle;
    String angleHint="",failure="";
    boolean angleOK;
    String tail="",deviceName="",note="连接前请退出串口助手";
    TextView status,power,info,caption;
    Button connect,arm,stop,mode,hold;
    Button terminalButton,wave;
    Scope scope;
    LinearLayout body;
    Terminal terminal;
    Pad left,right;
    SeekBar slider;
    int dp(int n){return (int)(getResources().getDisplayMetrics().density*n+.5f);}
    long now(){return SystemClock.elapsedRealtime();}
    GradientDrawable box(int color){
        GradientDrawable g=new GradientDrawable();g.setColor(color);g.setCornerRadius(dp(14));return g;
    }
    LinearLayout row(boolean column){
        LinearLayout r=new LinearLayout(this);r.setOrientation(column?1:0);r.setGravity(Gravity.CENTER);
        r.setMotionEventSplittingEnabled(true);return r;
    }
    void add(LinearLayout r,View v,int w,int h,float weight){
        LinearLayout.LayoutParams lp=new LinearLayout.LayoutParams(w>0?dp(w):w,h>0?dp(h):h,weight);
        lp.setMargins(dp(4),dp(2),dp(4),dp(2));r.addView(v,lp);
    }
    TextView label(String s,int color,int size){
        TextView t=new TextView(this);t.setText(s);t.setTextColor(color);t.setTextSize(size);
        t.setGravity(Gravity.CENTER);t.setIncludeFontPadding(false);return t;
    }
    Button button(String s,int fg,int bg){
        Button b=new Button(this);b.setText(s);b.setTextColor(fg);b.setTextSize(15);
        b.setTypeface(Typeface.DEFAULT_BOLD);b.setBackground(box(bg));b.setPadding(0,0,0,0);
        b.setMinWidth(0);b.setMinHeight(0);b.setMinimumHeight(0);return b;
    }
    public void onCreate(Bundle saved){
        super.onCreate(saved);
        radio=getSystemService(BluetoothManager.class).getAdapter();
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        LinearLayout root=row(true);root.setBackgroundColor(BG);
        root.setOnApplyWindowInsetsListener((v,i)->{
            v.setPadding(dp(10)+i.getSystemWindowInsetLeft(),i.getSystemWindowInsetTop()+dp(3),
                dp(10)+i.getSystemWindowInsetRight(),i.getSystemWindowInsetBottom()+dp(3));return i;
        });
        LinearLayout top=row(false),mid=row(true);
        body=row(false);
        add(root,top,-1,46,0);add(root,body,-1,0,1);
        mode=button("摇杆遥控 ⇄",GREEN,PANEL);
        add(top,mode,126,40,0);
        mode.setOnClickListener(v->{
            if(drive.state!=Drive.IDLE)return;
            center();drive.balanceOnly=!drive.balanceOnly;failure="";render();
        });
        status=label("未连接",INK,14);add(top,status,0,-1,1);
        terminalButton=button("调参终端",BLUE,PANEL);add(top,terminalButton,100,40,0);
        terminalButton.setOnClickListener(v->terminal.toggle());
        wave=button("波形",GREEN,PANEL);add(top,wave,64,40,0);
        wave.setOnClickListener(v->scope.toggle());
        connect=button("连接 BLE",GREEN,PANEL);add(top,connect,116,40,0);
        left=new Pad(true);right=new Pad(false);
        add(body,left,0,-1,1);add(body,mid,0,-1,.92f);add(body,right,0,-1,1);
        power=label("前后速度   50%",INK,14);add(mid,power,-1,23,0);
        slider=new SeekBar(this);slider.setMax(80);slider.setProgress(30);
        slider.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener(){
            public void onStartTrackingTouch(SeekBar s){}
            public void onStopTrackingTouch(SeekBar s){}
            public void onProgressChanged(SeekBar s,int v,boolean user){
                drive.power=v+20;power.setText("前后速度   "+drive.power+"%");
            }
        });add(mid,slider,-1,34,0);
        caption=label("未连接",DIM,13);add(mid,caption,-1,0,1);
        arm=button("长按启动",BG,GREEN);stop=button("停  机",BG,RED);
        hold=button("退出遥控 · 保持平衡",BG,BLUE);
        hold.setOnClickListener(v->{if(ready && !drive.locked)suspendMotion();});
        add(mid,arm,-1,44,0);add(mid,hold,-1,44,0);add(mid,stop,-1,49,0);
        info=label(note,DIM,12);add(root,info,-1,30,0);
        terminal=new Terminal(this,top,root);
        scope=new Scope(this,root);
        setContentView(root);
        connect.setOnClickListener(v->{ if(link!=null) close("已断开");else choose(); });
        arm.setOnLongClickListener(v->{
            if(!ready || !visible || left.touched || right.touched)return true;
            if(drive.state==Drive.UNKNOWN){
                new AlertDialog.Builder(this).setMessage("确认电机动力已切断、双轮停稳后，才能复位遥控界面。")
                    .setPositiveButton("已断动力",(a,b)->{drive.reset(Drive.IDLE,now());render();})
                    .setNegativeButton("取消",null).show();
            } else if(drive.state==Drive.RUN && drive.locked && !drive.balanceOnly){
                if(drive.resumeControl()){center();note="可以操纵";render();}
            } else if(busy){
                failure="蓝牙忙，请稍后重试";render();
            } else if(!drive.balanceOnly && (now()-lastAngle>2300 || !angleOK)){
                failure=now()-lastAngle>2300?"未收到角度回包，请检查写入通道":"未启动 · 请调整姿态";
                render();
            } else if(drive.arm(now())){
                failure="";note=drive.balanceOnly?"发送 B":"正在发送回中和启动帧";send();render();
            }
            return true;
        });
        stop.setOnClickListener(v->{if(ready)halt();});
        render();ui.post(loop);
    }
    void center(){left.release();right.release();}
    void halt(){center();drive.stop(now());note="等待停机确认，请护住车身";send();render();}
    void render(){
        boolean run=drive.state==Drive.RUN;
        boolean idle=drive.state==Drive.IDLE;
        boolean tuning=terminal.open;
        boolean chart=scope.open, takeover=tuning&&run&&drive.balanceOnly;
        terminalButton.setText(drive.takingOver?"接管中…":takeover?"切到遥控":tuning?"返回遥控":"调参终端");
        terminalButton.setEnabled(idle||(takeover&&!drive.takingOver&&!terminal.stopPending));
        terminalButton.setAlpha(terminalButton.isEnabled()?1f:.45f);
        terminalButton.setVisibility(chart?View.GONE:View.VISIBLE);
        wave.setText(chart?"返回":"波形");
        wave.setEnabled(chart||((idle||run)&&!drive.takingOver));
        terminal.panel.setVisibility(tuning&&!chart?View.VISIBLE:View.GONE);
        terminal.stop.setVisibility(tuning||chart?View.VISIBLE:View.GONE);
        terminal.stop.setEnabled(ready);
        mode.setVisibility(tuning||chart?View.GONE:View.VISIBLE);
        body.setVisibility(tuning||chart?View.GONE:View.VISIBLE);
        info.setVisibility(tuning||chart?View.GONE:View.VISIBLE);
        status.setText(ready?"●  "+deviceName+"   ·   BLE":link==null?"未连接":"正在连接…");
        if(tuning){
            terminal.stop.setEnabled(ready);
            terminal.send.setEnabled(ready);
            terminal.send.setAlpha(ready?1f:.5f);
            if(ready)status.setText(deviceName+"  ·  "+(idle?"调参终端":run?"平衡中 · 只读":drive.state==Drive.UNKNOWN?"停机未确认":drive.state==Drive.STOP?"停机中":"等待启动"));
        }
        status.setTextColor(ready?GREEN:DIM);
        connect.setText(link==null?"连接 BLE":ready?"断开":"取消");
        connect.setEnabled((!ready||idle||drive.state==Drive.UNKNOWN)&&terminal.queue.isEmpty()&&!terminal.stopPending);
        mode.setText(drive.balanceOnly?"原地平衡 ⇄":"摇杆遥控 ⇄");
        mode.setEnabled(idle);
        boolean steering=ready&&run&&!drive.locked&&!drive.balanceOnly;
        hold.setVisibility(steering?View.VISIBLE:View.GONE);
        arm.setVisibility(steering?View.GONE:View.VISIBLE);
        boolean blocked=drive.balanceOnly||(run&&drive.locked);
        slider.setEnabled(!blocked);
        left.setAlpha(blocked?.4f:1f);
        right.setAlpha(blocked?.4f:1f);
        boolean enabled=ready&&(idle||drive.state==Drive.UNKNOWN||(run&&drive.locked&&!drive.balanceOnly));
        arm.setEnabled(enabled);arm.setAlpha(enabled?1f:.45f);
        arm.setText(drive.state==Drive.UNKNOWN?"长按复位":run?(drive.locked&&!drive.balanceOnly?"长按恢复操纵":"平衡中"):drive.balanceOnly?"长按启动 B":"长按启动遥控");
        stop.setEnabled(ready);stop.setAlpha(ready?1f:.4f);
        caption.setText(!ready?"未连接 · 摇杆预览":idle?"待机 · 仅预览":run?(drive.locked?"已回中 · 保持平衡":"遥控中 · 松杆回中"):drive.state==Drive.UNKNOWN?"请独立断电":drive.state==Drive.STOP?"正在停机":"等待 RC ON");
        if(ready && drive.balanceOnly){
            if(run)caption.setText("BAL start · 摇杆关闭");
            else if(idle)caption.setText("仅平衡 · 不接管摇杆");
            else if(drive.state==Drive.WAIT)caption.setText("等待 BAL start");
        }
        if(ready && idle && !failure.isEmpty())caption.setText(failure);
        info.setText(ready&&idle&&now()-lastAngle<2500&&!angleHint.isEmpty()?angleHint:note);
    }
    class Pad extends View {
        final boolean vertical;
        final Paint pen=new Paint(Paint.ANTI_ALIAS_FLAG);
        boolean touched,liveTouch; int value,owner=-1;float r,origin;
        Pad(boolean vertical){super(Pilot.this);this.vertical=vertical;setContentDescription(vertical?"前进和后退":"左转和右转");}
        void release(){touched=liveTouch=false;owner=-1;value=0;if(vertical)drive.y=0;else drive.x=0;invalidate();}
        protected void onDraw(Canvas c){
            float x=getWidth()/2f,y=getHeight()/2f;
            r=Math.min(x-dp(10),y-dp(29));
            if(r<1)return;
            int accent=vertical?GREEN:BLUE;
            pen.setStyle(Paint.Style.FILL);pen.setColor(PANEL);c.drawCircle(x,y,r,pen);
            pen.setStyle(Paint.Style.STROKE);pen.setStrokeWidth(dp(1));pen.setColor(0xff325064);
            c.drawCircle(x,y,r,pen);c.drawCircle(x,y,r*.69f,pen);
            pen.setStrokeCap(Paint.Cap.ROUND);pen.setStrokeWidth(dp(3));
            float dx=vertical?0:r*.69f,dy=vertical?r*.69f:0;
            c.drawLine(x-dx,y-dy,x+dx,y+dy,pen);
            float a=x+dx*value/90,b=y+dy*value/90;
            pen.setColor(accent);c.drawLine(x,y,a,b,pen);pen.setStyle(Paint.Style.FILL);
            c.drawCircle(a,b,r*.26f,pen);pen.setColor(BG);c.drawCircle(a,b,r*.08f,pen);
            pen.setTextAlign(Paint.Align.CENTER);pen.setTextSize(dp(14));pen.setColor(INK);
            c.drawText(vertical?"前进   /   后退":"左转   /   右转",x,y-r-dp(9),pen);
            pen.setColor(accent);c.drawText(String.valueOf(vertical?-value:value),x,y+r+dp(19),pen);
        }
        public boolean onTouchEvent(MotionEvent e){
            if(drive.state==Drive.RUN && drive.locked)return false;
            int action=e.getActionMasked();
            if(action==MotionEvent.ACTION_DOWN){
                if(r<1)return false;
                liveTouch=ready&&visible&&drive.state==Drive.RUN&&!drive.locked;
                origin=vertical?e.getY():e.getX();
                owner=e.getPointerId(0); touched=true;
            }
            if(action==MotionEvent.ACTION_CANCEL || action==MotionEvent.ACTION_UP ||
                (action==MotionEvent.ACTION_POINTER_UP&&e.getPointerId(e.getActionIndex())==owner)){
                release();return true;
            }
            int i=e.findPointerIndex(owner);
            if(i>=0){
                float z=(vertical?e.getY(i):e.getX(i))-origin;
                value=Math.max(-90,Math.min(90,Math.round(z*90/(r*.69f))));
                if(liveTouch&&ready&&visible&&drive.state==Drive.RUN&&!drive.locked){
                    if(vertical)drive.y=value;else drive.x=value;
                }
                invalidate();
            }
            return true;
        }
    }
    ArrayAdapter<String> list;
    final ArrayList<BluetoothDevice> devices=new ArrayList<>();
    BluetoothLeScanner scanner;
    AlertDialog picker;
    final ScanCallback scan=new ScanCallback(){
        public void onScanResult(int t,ScanResult r){ui.post(()->{if(scanning)addDevice(r.getDevice());});}
        public void onScanFailed(int err){ui.post(()->{note="扫描失败 "+err+"，请检查蓝牙和权限";render();});}
    };
    void addDevice(BluetoothDevice d){
        if(devices.contains(d))return;
        String name=d.getName();
        if(name==null)name="未命名";
        int index="HC-05".equalsIgnoreCase(name)||"A2:6E:2E:E2:C9:90".equalsIgnoreCase(d.getAddress())?0:devices.size();
        devices.add(index,d);list.insert(name+"   "+d.getAddress(),index);
    }
    void endScan(){
        if(scanning&&scanner!=null)try{scanner.stopScan(scan);}catch(RuntimeException ignored){}
        scanning=false;
    }
    String[] perms(){return Build.VERSION.SDK_INT>=31?
        new String[]{"android.permission.BLUETOOTH_CONNECT","android.permission.BLUETOOTH_SCAN"}:
        new String[]{"android.permission.ACCESS_FINE_LOCATION"};}
    public void onRequestPermissionsResult(int code,String[] names,int[] results){
        super.onRequestPermissionsResult(code,names,results);
        if(code!=7)return;
        for(String p:perms())if(checkSelfPermission(p)!=PackageManager.PERMISSION_GRANTED){
            note="请在应用权限中允许附近设备或定位";render();return;
        }
        choose();
    }
    void choose(){
        for(String p:perms())if(checkSelfPermission(p)!=0){requestPermissions(perms(),7);return;}
        if(radio==null||!radio.isEnabled()){note="请先打开蓝牙";render();return;}
        devices.clear();list=new ArrayAdapter<>(this,android.R.layout.simple_list_item_1);
        picker=new AlertDialog.Builder(this).setTitle("选择 HC-05 · 已配对及附近设备")
            .setAdapter(list,(dialog,i)->{endScan();open(devices.get(i));})
            .setNegativeButton("取消",null).show();
        picker.setOnDismissListener(d->endScan());
        for(BluetoothDevice d:radio.getBondedDevices())addDevice(d);
        scanner=radio.getBluetoothLeScanner();
        if(scanner!=null){
            scanning=true;scanner.startScan(scan);
            AlertDialog current=picker;
            ui.postDelayed(()->{if(current==picker)endScan();},12000);
        }
    }
    void open(BluetoothDevice d){
        String n=d.getName();deviceName=n==null?d.getAddress():n;
        note="正在查找可写及通知通道…";started=now();
        try{link=d.connectGatt(this,false,cb,BluetoothDevice.TRANSPORT_LE);}
        catch(RuntimeException ex){note="无法连接，请检查蓝牙权限";}
        render();
    }
    void close(String why){
        BluetoothGatt old=link;link=null;
        if(old!=null)try{old.disconnect();old.close();}catch(RuntimeException ignored){}
        if(drive.state!=Drive.IDLE)why+=" · 停机未确认，请独立断电";
        terminal.disconnected(why);scope.stream.disconnect();scope.renew=0;
        tx=rx=null;ready=busy=angleOK=false;tail=angleHint=failure="";center();drive.reset(Drive.IDLE,now());note=why;render();
    }
    static final UUID CCC=UUID.fromString("00002902-0000-1000-8000-00805f9b34fb");
    boolean writable(BluetoothGattCharacteristic c){return (c.getProperties()&12)!=0;}
    boolean notifyCap(BluetoothGattCharacteristic c){return (c.getProperties()&48)!=0 && c.getDescriptor(CCC)!=null;}
    String id(UUID u){return u.toString().substring(0,8);}
    void channels(BluetoothGatt g){
        ArrayList<BluetoothGattCharacteristic[]> pairs=new ArrayList<>();
        ArrayList<String> names=new ArrayList<>();
        for(BluetoothGattService s:g.getServices()){
            String service=id(s.getUuid());
            if(service.startsWith("000018"))continue;
            for(BluetoothGattCharacteristic a:s.getCharacteristics())if(writable(a))
                for(BluetoothGattCharacteristic b:s.getCharacteristics())if(notifyCap(b)){
                    String w=id(a.getUuid()),r=id(b.getUuid());
                    boolean known=(service.equals("0000ffe0")&&w.equals("0000ffe1")&&a==b)||
                        (service.equals("6e400001")&&w.equals("6e400002")&&r.equals("6e400003"));
                    if(known){subscribe(g,a,b);return;}
                    pairs.add(new BluetoothGattCharacteristic[]{a,b});
                    names.add(service+"  写 "+w+"  收 "+r);
                }
        }
        if(pairs.isEmpty()){close("未发现可同时写入和接收的 BLE 串口");return;}
        if(pairs.size()==1){subscribe(g,pairs.get(0)[0],pairs.get(0)[1]);return;}
        started=now();
        new AlertDialog.Builder(this).setTitle("按串口助手配置选择通道")
            .setItems(names.toArray(new String[0]),(d,i)->{
                if(g==link)subscribe(g,pairs.get(i)[0],pairs.get(i)[1]);
            }).setOnCancelListener(d->{if(g==link)close("取消选择");}).show();
    }
    void subscribe(BluetoothGatt g,BluetoothGattCharacteristic a,BluetoothGattCharacteristic b){
        tx=a;rx=b;
        tx.setWriteType((a.getProperties()&8)!=0?BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT:
            BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE);
        BluetoothGattDescriptor desc=b.getDescriptor(CCC);
        desc.setValue((b.getProperties()&16)!=0?BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE:
            BluetoothGattDescriptor.ENABLE_INDICATION_VALUE);
        if(!g.setCharacteristicNotification(b,true)||!g.writeDescriptor(desc))close("订阅失败，请断开串口助手");
    }
    final BluetoothGattCallback cb=new BluetoothGattCallback(){
        public void onConnectionStateChange(BluetoothGatt g,int code,int state){
            ui.post(()->{
                if(link!=g)return;
                if(code!=0||state==BluetoothProfile.STATE_DISCONNECTED){close("连接断开 "+code);return;}
                if(state==BluetoothProfile.STATE_CONNECTED&&!g.discoverServices())close("服务发现失败");
            });
        }
        public void onServicesDiscovered(BluetoothGatt g,int code){
            ui.post(()->{if(link==g){if(code==0)channels(g);else close("服务错误 "+code);}});
        }
        public void onDescriptorWrite(BluetoothGatt g,BluetoothGattDescriptor d,int code){
            ui.post(()->{
                if(link!=g)return;
                if(code!=0){close("订阅错误 "+code);return;}
                g.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH);
                ready=true;note="已订阅   写 "+id(tx.getUuid())+"   收 "+id(rx.getUuid());render();
                if(terminal.open)terminal.message(note);
            });
        }
        public void onCharacteristicChanged(BluetoothGatt g,BluetoothGattCharacteristic c){
            final byte[] chunk=c.getValue().clone();
            ui.post(()->{
                if(link!=g||c!=rx)return;
                tail+=scope.stream.feed(chunk,now());
                int i;
                while((i=tail.indexOf('\n'))>=0){
                    String line=tail.substring(0,i).trim();tail=tail.substring(i+1);
                    if(!line.isEmpty()){
                        terminal.receive(line);
                        int previous=drive.state;
                        if(previous==Drive.WAIT && (line.startsWith("ERR ") || line.equals("CAL ERROR") || line.equals("BAL locked"))){
                            failure=line.equals("BAL locked")?"倒地锁定 · 已请求复位":
                                line.equals("CAL ERROR")?"校准失败":line.equals("ERR not ready")?"姿态未稳定":line;
                            halt();
                        } else drive.reply(line,now());
                        if(previous!=drive.state)center();
                        if(line.startsWith("A trim=")){
                            angleHint=line;angleOK=false;
                            lastAngle=now();
                            int rel=line.indexOf(" rel=");
                            if(rel>0 && line.endsWith(" deg")){
                                try{
                                    float delta=Float.parseFloat(line.substring(rel+5,line.length()-4));
                                    angleOK=Math.abs(delta)<=3;
                                    if(failure.startsWith("未收到角度") || (angleOK && failure.startsWith("未启动")))failure="";
                                    angleHint="偏离平衡角 "+delta+"°   ·   "+
                                        (Math.abs(delta)>3?"请往"+(delta<0?"前":"后")+"扶至 ±3° 内":"角度符合 · 稳住车身，双杆松开再长按");
                                }catch(NumberFormatException ignored){}
                            }
                        }
                        if(!line.startsWith("MPU OK")){note=line;render();}
                    }
                }
                if(tail.length()>256)tail="";
            });
        }
        public void onCharacteristicWrite(BluetoothGatt g,BluetoothGattCharacteristic c,int code){
            ui.post(()->{
                if(g!=link||c!=tx)return;
                busy=false;
                if(code!=0){close("写入错误 "+code);return;}
                if(terminal.open){terminal.pump();return;}
                if(drive.state==Drive.STOP && sent<drive.since)send();
                else if(drive.state==Drive.RUN && !drive.balanceOnly){
                    if(drive.locked && drive.moving){send();return;}
                    drive.checkGap(now());
                    drive.neutralWritten(!left.touched && !right.touched);
                    if(now()-lastControl<=200 && now()-sent>=Drive.PERIOD_MS)send();
                }
            });
        }
    };
    void send(){
        if(!ready||busy)return;
        sent=now();
        byte[] frame=drive.packet(sent);
        if(frame!=null)write(frame);
    }
    void write(byte[] frame){
        tx.setValue(frame);
        if(drive.state==Drive.RUN&&!drive.locked){
            caption.setText(drive.needRelease?"发送延迟 · 请松开双杆":"遥控中 · 松杆回中");
            info.setText("RC ON  ·  目标 "+Drive.rpm(frame[2])+" rpm  ·  转向 "+(-frame[3])+"  ·  最长发送间隔 "+drive.peakGap+" ms");
        }
        try{busy=link.writeCharacteristic(tx);}catch(RuntimeException e){busy=false;}
        if(!busy)close("发送失败");
    }
    void suspendMotion(){
        center();
        if(drive.state==Drive.PRIME||drive.state==Drive.WAIT)halt();
        else if(drive.holdBalance()){
            note="目标 0 rpm · 转向 0 · 长按恢复操纵";send();render();
        }
    }
    final Runnable loop=new Runnable(){
        public void run(){
            long t=now();
            if(link!=null&&!ready&&t-started>30000)close("连接超时，请关闭其他蓝牙工具");
            if(busy&&t-sent>600)close("蓝牙写入超时");
            scope.update(t);
            if(ready){
                if(drive.takingOver && t-drive.requestedAt>=1500){
                    drive.takingOver=false;
                    terminal.message("未收到 RC READY，已留在终端，请核对固件和车身状态");render();
                }
                if(visible && !busy && !drive.takingOver && !terminal.stopPending && terminal.queue.isEmpty()
                        && (drive.state==Drive.IDLE || (drive.state==Drive.RUN && drive.balanceOnly))
                        && t>=scope.renew && !arm.isPressed()){
                    scope.renew=t+6000;sent=t;write(new byte[]{'V','2',10});
                }
                if(drive.state==Drive.RUN&&!drive.locked&&t-lastControl>200)suspendMotion();
                int state=drive.state;drive.limit(t);
                if(state!=drive.state){
                    if(state==Drive.WAIT)failure=drive.balanceOnly?"未收到 BAL start":"未收到 RC ON · 检查轮速与姿态";
                    note=drive.state==Drive.UNKNOWN?"未确认停机，请切断动力":"启动未确认，发送停机";
                    if(terminal.open)terminal.append("!",note,RED);
                    render();
                }
                if(!scope.open&&!terminal.open&&drive.state==Drive.IDLE&&visible&&!busy&&!arm.isPressed()&&t-sent>450&&t-lastQuery>900){
                    lastQuery=sent=t;
                    write(new byte[]{'A',10});
                }
                if(drive.state==Drive.RUN&&!drive.balanceOnly){
                    drive.checkGap(t);
                    if(drive.needRelease&&!drive.locked)caption.setText("发送延迟 · 请松开双杆");
                    if(t-sent>=Drive.PERIOD_MS)send();
                }else if(drive.state!=Drive.IDLE&&drive.state!=Drive.UNKNOWN&&t-sent>=60)send();
            }
            lastControl=t;
            ui.postDelayed(this,drive.state==Drive.RUN&&!drive.balanceOnly?10:20);
        }
    };
    protected void onResume(){super.onResume();visible=true;}
    protected void onActivityResult(int code,int result,Intent data){
        super.onActivityResult(code,result,data);
        if(code==Scope.SAVE && result==RESULT_OK && data!=null)scope.save(data.getData());
    }
    protected void onPause(){visible=false;drive.takingOver=false;render();suspendMotion();endScan();super.onPause();}
    public void onWindowFocusChanged(boolean has){
        super.onWindowFocusChanged(has);
        if(!has&&left!=null)suspendMotion();
    }
    public void onBackPressed(){
        if(scope.open){scope.toggle();return;}
        if(terminal.open){if(drive.state==Drive.IDLE)terminal.toggle();return;}
        if(drive.state!=Drive.IDLE){suspendMotion();note="请先停机，再退出";render();return;}
        super.onBackPressed();
    }
    protected void onDestroy(){endScan();close("已退出");ui.removeCallbacksAndMessages(null);super.onDestroy();}
}
