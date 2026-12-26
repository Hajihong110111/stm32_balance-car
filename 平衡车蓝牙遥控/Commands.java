package cn.feisi.pilot;

import java.nio.charset.StandardCharsets;
import java.util.Locale;

// One firmware command per user action. Only send a newline after the last byte.
final class Commands {
    static String parse(String input){
        if(!input.matches("[ -~\\t]+")) throw new IllegalArgumentException("每次只发送一行英文命令");
        String cmd=input.trim().replaceAll("[ \\t]+"," ").toUpperCase(Locale.ROOT);
        if(cmd.length()>63)throw new IllegalArgumentException("命令最多 63 个字符");
        if(cmd.matches("[PIASBWCR]"))return cmd;
        String[] parts=cmd.split(" ");
        boolean angle=parts[0].equals("A");
        if(!(angle && parts.length==2) && !(parts[0].matches("[12]") && parts.length==4))
            throw new IllegalArgumentException("格式：1 Kp Ki Kd、2 Kp Ki Kd 或 A 角度");
        for(int i=1;i<parts.length;i++){
            if(!parts[i].matches("[+-]?(?:[0-9]+(?:\\.[0-9]*)?|\\.[0-9]+)"))
                throw new IllegalArgumentException("请输入十进制数字，参数之间用空格分隔");
            double n=Double.parseDouble(parts[i]);
            if(angle && Math.abs(n)>12)throw new IllegalArgumentException("平衡角范围 −12° 至 12°");
            if(!angle && (n<0 || n>1000))throw new IllegalArgumentException("增益超出固件范围 0 至 1000");
        }
        return cmd;
    }
    static String confirm(String cmd){
        switch(cmd){
            case "B":return "将启动原地平衡，车轮可能立即转动。请先确认车身已扶正、有防倒保护且可独立断电。";
            case "W":return "将当前两组 PID 和平衡角写入 Flash，覆盖上次保存的参数。";
            case "R":return "将两组 PID 和平衡角恢复为固件默认值，并覆盖已保存的参数。";
            case "C":return "请切断电机动力，车身完全静止后再开始 MPU 校准。";
            default:return null;
        }
    }
    static byte[][] packets(String cmd){
        byte[] bytes=(parse(cmd)+"\n").getBytes(StandardCharsets.US_ASCII);
        byte[][] chunks=new byte[(bytes.length+19)/20][];
        for(int i=0;i<chunks.length;i++)
            chunks[i]=java.util.Arrays.copyOfRange(bytes,20*i,Math.min(20*i+20,bytes.length));
        return chunks;
    }
}
