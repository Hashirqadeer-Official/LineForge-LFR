package com.lineforge.lfr;
import java.util.*;
public class ProtocolSelfTest {
  static class Collector implements Protocol.Listener {
    List<Integer> types=new ArrayList<>(), replies=new ArrayList<>();
    byte[] status, cal;
    int ignored=0, crcErrors=0;
    @Override public void onPacket(int t,byte[] p){types.add(t);if(t==Protocol.STATUS)status=p;if(t==Protocol.CALIBRATION)cal=p;}
    @Override public void onLegacyStatus(byte[] s){status=s;types.add(0xD0);}
    @Override public void onReply(int b){replies.add(b);}
    @Override public void onDiscarded(int n,boolean bad){if(bad)crcErrors++;else ignored+=n;}
  }
  static void yes(boolean cond,String msg){if(!cond)throw new RuntimeException(msg);}
  public static void main(String[] args) {
    Random rnd=new Random(42);
    Collector c=new Collector(); Protocol.Parser p=new Protocol.Parser(c);
    byte[] stat={40,0,0,0,1,0,1,0};
    byte[] valid=Protocol.frame(Protocol.STATUS,7,stat);
    byte[] noise={(byte)0xFB,(byte)0xEA,(byte)0x00,(byte)0xD4,(byte)0xCC};
    p.feed(noise,noise.length);
    for(int i=0;i<valid.length;i++)p.feed(new byte[]{valid[i]},1);
    yes(c.types.size()==1 && c.types.get(0)==Protocol.STATUS,"framed status not recovered");
    yes(Arrays.equals(c.status,stat),"PID incorrect");
    // corrupted status, followed by good telemetry despite random read boundaries.
    byte[] wrong=valid.clone();wrong[wrong.length-1]^=3;
    byte[] levels=new byte[13];for(int i=0;i<8;i++)levels[i]=(byte)(i*30);levels[8]=(byte)0xAC;levels[9]=0x0D;levels[10]=0x07;
    byte[] sensor=Protocol.frame(Protocol.SENSORS,8,levels);
    byte[] test=new byte[wrong.length+sensor.length];System.arraycopy(wrong,0,test,0,wrong.length);System.arraycopy(sensor,0,test,wrong.length,sensor.length);
    int at=0;while(at<test.length){int n=Math.min(test.length-at,1+rnd.nextInt(5));p.feed(Arrays.copyOfRange(test,at,at+n),n);at+=n;}
    yes(c.crcErrors>0,"corruption not counted");yes(c.types.contains(Protocol.SENSORS),"failed to recover after bad frame");
    byte[] cal=new byte[32];for(int i=0;i<32;i++)cal[i]=(byte)(i+20);
    byte[] cf=Protocol.frame(Protocol.CALIBRATION,9,cal);
    p.feed(cf,cf.length);yes(Arrays.equals(c.cal,cal),"bad calibration decode");
    // original 9 byte status with XOR still accepted for rollback firmware.
    byte[] legacy=new byte[9];legacy[0]=(byte)0xD0;System.arraycopy(stat,0,legacy,1,7);
    int crc=0;for(int i=1;i<8;i++)crc^=(legacy[i]&255);legacy[8]=(byte)crc;
    p.feed(legacy,legacy.length);yes(c.types.contains(0xD0),"legacy status rejected");
    p.feed(new byte[]{0x06,0x15,(byte)0xC1},3);yes(c.replies.size()==3,"one-byte replies invalid");
    yes(Protocol.frame(Protocol.SENSORS,1,new byte[13]).length==19,"telemetry frame size");
    // Rule settings (0x54) and counters (0x55) frames, split like BLE notifications.
    byte[] params=new byte[16];for(int i=0;i<16;i++)params[i]=(byte)(i+1);
    byte[] counters={5,0,7,0,3,2,1,4,4,0};
    byte[] both=new byte[0];
    for(byte[] f:new byte[][]{Protocol.frame(Protocol.PARAMS,10,params),Protocol.frame(Protocol.COUNTERS,11,counters)}){
      byte[] n=Arrays.copyOf(both,both.length+f.length);System.arraycopy(f,0,n,both.length,f.length);both=n;}
    int before=c.types.size();
    for(int i=0;i<both.length;i+=20){int n=Math.min(20,both.length-i);p.feed(Arrays.copyOfRange(both,i,i+n),n);}
    yes(c.types.size()==before+2 && c.types.contains(Protocol.PARAMS) && c.types.contains(Protocol.COUNTERS),"settings/counters frames not decoded");
    // Full 41-setting frame (firmware with D filter + acceleration) and the 18-byte counters frame.
    byte[] params41=new byte[41];for(int i=0;i<41;i++)params41[i]=(byte)i;
    byte[] f41=Protocol.frame(Protocol.PARAMS,12,params41);
    yes(params41.length<=Protocol.MAX_PAYLOAD,"41 settings must fit one frame");
    before=c.types.size();
    for(int i=0;i<f41.length;i+=20){int n=Math.min(20,f41.length-i);p.feed(Arrays.copyOfRange(f41,i,i+n),n);}
    byte[] cnt18=Protocol.frame(Protocol.COUNTERS,13,new byte[18]);p.feed(cnt18,cnt18.length);
    yes(c.types.size()==before+2,"41-byte settings / 18-byte counters frame not decoded");
    // Settings upload: 41 x [23,id,24,value] split for the smallest and the requested MTU.
    byte[] upload=new byte[41*4];
    for(int id=1;id<=41;id++){int k=(id-1)*4;upload[k]=23;upload[k+1]=(byte)id;upload[k+2]=24;upload[k+3]=(byte)id;}
    for(int mtu:new int[]{23,247}){
      List<byte[]> chunks=Protocol.splitForWrite(upload,mtu-3);int total=0;
      for(byte[] ch:chunks){yes(ch.length%2==0 && ch.length<=mtu-3,"chunk breaks a [command,value] pair or MTU");total+=ch.length;}
      yes(total==upload.length,"upload bytes lost");
      yes(chunks.size()<=9,"too many BLE writes for one upload");
    }
    System.out.println("PASS: garbage recovery, CRC failure, fragmented stream, 19B telemetry, 32B calibration, legacy status, ACKs, 41 settings, upload split");
  }
}
