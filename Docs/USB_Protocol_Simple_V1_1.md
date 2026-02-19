# USB Protocol Simple V1.1 (HS CDC)

A **minimal, reliable** binary protocol over USB CDC (byte-stream).

## Frame format (little-endian)
```
SOF(2)   VER(1) CMD(1) SEQ(1) LEN(2)   PAYLOAD(LEN)   CRC16(2)
55 AA      01     ..     ..   LL HH      ...            CL CH
```
- **SOF**: fixed bytes `0x55 0xAA`.
- **VER**: `0x01`.
- **CMD**: command id.
- **SEQ**: request sequence (0..255). Host increments each request; device echoes it.
- **LEN**: payload length (0..2048 recommended).
- **CRC16**: CRC-16/CCITT-FALSE over bytes **[VER..PAYLOAD]** (SOF and CRC excluded).

CRC16/CCITT-FALSE parameters:
- poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000.

### Stream re-framing rule
USB CDC can merge/split packets. Receiver must:
1) scan for SOF, 2) read header+LEN, 3) wait until full frame, 4) CRC check, 5) dispatch.
If header/CRC invalid, drop 1 byte and re-sync.

## ACK response
For every Host→Device request, device replies with:
- `CMD_ACK = CMD | 0x80`
- payload:
```
STATUS(1)  SEQ_ECHO(1)  DATA(optional)
```

Status codes:
- 0x00 OK
- 0x01 CRC error (frame rejected)
- 0x02 Bad length
- 0x03 Unknown command
- 0x04 Range error
- 0x05 Busy
- 0x06 Invalid address

## Pixel addressing (fixed)
Pixel Address comes from Hardware Project:
```
addr12 = (dacsel<<9) | muxword
```
- `muxword`: low 9 bits (FMC_D0 D1 D2 D3 D4 D5 D6 D7 D8)
- `dacsel`: low 3 bits (FMC_A0 A1 A2)
- In protocol, `addr_u16` uses **low 12 bits** as addr12.

## Commands
### 0x01 PING
- REQ payload: empty
- ACK data: optional `fw_u16` (0)

### 0x10 SET_PIXELS_BY_ADDR16
Write pixels by hardware Pixel address.
- REQ payload: repeat N Pixels (4 bytes each)
```
addr_u16  volt_u16
```
- `addr_u16`: low 12 bits are `addr12`.
- `volt_u16`: low 12 bits are the **RAW 12-bit DAC code** (0..4095).

ACK data (4 bytes):
```
applied_u16  bad_u16
```
- `applied`: Pixels applied
- `bad`: Pixels with unknown addr12
If `bad>0`, STATUS will be 0x06 (invalid address) but valid entries are still applied.

### 0x12 SET_PIXELS_BY_INDEX
Write pixels by pixel index.
- REQ payload: repeat N entries (4 bytes each)
```
index_u16  volt_u16
```
- `index_u16`: 0..3071
- `volt_u16`: low 12 bits are RAW DAC code.

ACK data (2 bytes):
```
applied_u16
```

### 0x30 GET_MAP_INFO
Host can verify that firmware mapping matches its expectation.
- REQ payload: empty
- ACK data (8 bytes):
```
map_crc32_u32  map_version_u32
```

