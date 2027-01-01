"""Convert authenticated schema 513 route fixtures for the 514 host tests only.
The firmware itself accepts only the 88-byte SEG. Never modify frozen exports.
"""
import binascii
import struct

def crc(data):
    return binascii.crc_hqx(data,65535)

def packet(seq,payload):
    body=struct.pack('<BBHH',2,17,seq,len(payload))+payload
    return b'\xa5\x5a'+body+struct.pack('<H',crc(body))

def transcode(buf,sizes):
    out=bytearray()
    lengths=[]
    assert len(buf)==sum(sizes)
    start=0
    for size in sizes:
        leg=buf[start:start+size]
        start+=size
        n0=len(out)
        old,new=bytearray(),bytearray()
        count=idx=0
        while leg:
            sof,ver,kind,seq,n=struct.unpack_from('<HBBHH',leg)
            assert (sof,ver,kind)==(0x5aa5,2,17)
            p=leg[8:8+n]
            assert leg[:10+n]==packet(seq,p)
            leg=leg[10+n:]
            if p[0]==0:
                assert not old and n==56 and p[2:4]==b'\0\0'
                count=p[1]
                token=p[4:8]
                assert 1<=count<=24
                q=p
            elif p[0]==1:
                assert n==80 and p[1]==idx<count and p[4:8]==token
                idx+=1
                q=p[:72]+bytes(8)+p[72:]
            else:
                assert n==8 and p[:2]==b'\2\0' and not leg and count==idx
                assert p[4:]==token and p[2:4]==struct.pack('<H',crc(old))
                q=p[:2]+struct.pack('<H',crc(new))+p[4:]
            old+=p
            new+=q
            out+=packet(seq,q)
        assert count and p[0]==2 and len(out)-n0==size+8*count
        lengths.append(len(out)-n0)
    return bytes(out),lengths
