package cn.feisi.pilot;
import java.nio.charset.StandardCharsets;
import java.io.ByteArrayOutputStream;

public class CommandsTest {
    public static void main(String[] args){
        String[] ok={"P","I","A","C","S","B","W","R","1 54 2 2.8","2 0.08 0.05 0",
            "A -4.25","2 0.01234567 0.09876543 0.00000000"};
        for(String cmd:ok){
            ByteArrayOutputStream line=new ByteArrayOutputStream();
            for(byte[] part:Commands.packets(cmd)){
                assert part.length>0 && part.length<=20;
                line.write(part,0,part.length);
            }
            assert new String(line.toByteArray(),StandardCharsets.US_ASCII).equals(cmd+"\n");
            assert (Commands.confirm(cmd)!=null)==cmd.matches("[WRCB]");
        }
        assert Commands.parse("  a  -4.25 ").equals("A -4.25");
        assert Commands.parse("2   .08\t0.05  0").equals("2 .08 0.05 0");
        for(String bad:new String[]{"M","T","P\nB","B\r","A 13","A NaN","A -12.1","2 1 2",
                "1 -1 0 0","2 0.02 1001 0","P I"," ","1 54 2 2.8 S","1 0 0 0\0"}){
            try{Commands.parse(bad);throw new AssertionError(bad);}
            catch(IllegalArgumentException expected){}
        }
        System.out.println("Terminal commands OK");
    }
}
