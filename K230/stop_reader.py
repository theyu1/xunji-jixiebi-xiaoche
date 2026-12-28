# K230 temporary receive-only diagnostics for the latched STM32 V4Native / StartFix.
# No camera/LED initialization, no UART writes, no changes to /sdcard/main.py.
# Run only while the vehicle is stopped/secured and actuator power is isolated.
def crc16(data):
    c=65535
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c=((c<<1) ^ (0x1021 if c&0x8000 else 0))&65535
    return c

def u16(b,i):
    return b[i]+(b[i+1]<<8)

def i16(b,i):
    v=u16(b,i)
    return v-65536 if v&32768 else v

def decode(buf):
    i=0;out=[]
    while i+2<=len(buf):
        if buf[i]!=187 or buf[i+1] not in (102,103):
            i+=1;continue
        length=7 if buf[i+1]==102 else 20
        if i+length>len(buf):break
        f=buf[i:i+length]
        if crc16(f[2:-2])!=u16(f,length-2):
            i+=1;continue
        if length==7:
            out.append(("STATUS",f[2],f[3],f[4]))
        else:
            ms=f[6]+(f[7]<<8)+(f[8]<<16)+(f[9]<<24)
            out.append(("STOP",f[2],f[3],f[4],f[5],ms,i16(f,10),i16(f,12),i16(f,14),i16(f,16)))
        i+=length
    return buf[i:],out

def main():
    import time,os
    from machine import FPIOA,UART
    fpioa=FPIOA()
    fpioa.set_function(10,FPIOA.UART1_RXD,ie=1,oe=0)
    port=UART(UART.UART1,115200)
    buf=b'';last=None;last_status=None
    print("K230 STOP READER / RX ONLY / do NOT save to main.py")
    try:
        while True:
            if hasattr(os,"exitpoint"):os.exitpoint()
            data=port.read(96)
            if data:
                buf,items=decode(buf+bytes(data))
                for item in items:
                    if item[0]=="STATUS":
                        if last_status!=item:
                            print("STATUS mode=%d color=%d token=%d"%item[1:])
                            last_status=item
                    elif last!=item:
                        print("STOP token=%d source=%d phase=%d mask=%02X ms=%d CPS_M1_M2_M3_M4=(%d,%d,%d,%d)"%item[1:])
                        print("Photograph this complete STOP line.")
                        last=item
            time.sleep_ms(40)
    finally:
        if hasattr(port,"deinit"):port.deinit()

if __name__=="__main__":
    main()
