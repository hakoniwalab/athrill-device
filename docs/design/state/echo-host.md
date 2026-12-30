# Echo host

Code: `src/models/echo_host.c`. Tests: `tests/state/echo_host.c`. Behind the access point of the [Wi-Fi](esp32-wifi.md).

A small computer on an Ethernet that is only in the simulation. A program gets an address from it, and what it sends comes back. As it lives in the virtual time,
each run is the same, and a snapshot has all of it.

Sources: RFC 791, 768, 792, 826, 862, 1122, 2131, 2132, 9293.

## 1. Parameters P

`rate`, clocks in a second. It is 192.168.77.1 and 02:00:00:00:00:BB, and gives the address 192.168.77.2.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `guest` | 6 bytes | the Ethernet address that spoke last |
| `packets` | u16 | the identification of the next IP packet |
| `connections` | 4 times | TCP connections to port 7: |
| `used` | bit | the others have no meaning without it |
| `syn` | bit | our SYN is not acknowledged |
| `ending` | bit | the other end sent its FIN |
| `fin` | bit | our FIN was sent |
| `port` | u16 | of the other end |
| `una` | u32 | our first number that is not acknowledged |
| `next` | u32 | the number that we want next |
| `window` | u16 | what the other end takes |
| `mss` | 1..1460 | the most bytes in a segment |
| `data` | 0..4096 bytes, `count` | what has to go back, from `una` on |
| `sent` | 0..`count` | how many of them were sent |
| `tries` | 0..7 | how often it was sent again |
| `due` | u64 | the clock at which it is sent again, 0: nothing is under way |

| Condition | |
|---|---|
| C01 | `used` : `mss` <> 0 |
| C02 | `sent` <= `count` |

## 3. F

`t` is the clock. An answer goes to the Ethernet address of the question. `room` = 4096 - count. `on` = syn or fin or sent > 0.
A segment has number, `next` as its acknowledgement, and `room` as its window.

```text
Z01  reset : all of X := 0
E01  a frame of less than 14 or more than 1514 bytes, or not to it or to all : nothing.  guest := its source
E02  neither ARP nor IPv4 : nothing
Q01  ARP request for 192.168.77.1 : the answer, with 0 up to 60 bytes
I01  IPv4 with options, in pieces, with a wrong length or check sum : nothing.  To another address than its own : nothing but for UDP
I02  a packet that is sent : number packets, then packets + 1. Time to live 64, both check sums
G01  ICMP echo request with a right check sum : the same as a reply
U01  UDP with another length than the packet's, or a wrong check sum, 0 is none : nothing
U02  to its port 7 : the same back
U03  to port 67, DHCP of a client, not for another server (option 54) : W := option 50, else ciaddr
U04  DISCOVER (option 53 = 1) : OFFER (2).  REQUEST (3) : W is 192.168.77.2 : ACK (5), else NAK (6).  Others : nothing
U05  the answer to all, 300 bytes : yiaddr 192.168.77.2, siaddr, options 53, 54, 51 (86400), 1, 3. A NAK has no yiaddr and only 53 and 54
S01  TCP with a wrong length or check sum : nothing
S02  not to port 7 or not from 192.168.77.2 : X01
S03  its port has a connection : S05 on.  Else SYN without ACK, RST and FIN, and one of the 4 is free : the lowest one : S04.  Else X01
S04  used, syn, port, una := port * 65536, next := number + 1, window, mss := option 2, at most 1460, 0 is 1460, without it 536, no data
     -> SYN ACK with option 2 = 1460.  due := t + 1 s
S05  RST : used := 0, the end
S06  without ACK, or with SYN : -> the SYN ACK again if syn, else an ACK. The end
S07  a := acknowledgement - una. 1 <= a <= syn + sent + fin : syn := 0; the bytes of it leave data, sent, una; tries := 0.
     Our FIN is one of them : used := 0, the end
S08  window := as told
S09  not syn, its number is next, not ending : as many of its bytes as room has : to data, next.  All of them, and it has FIN : ending, next + 1
S10  syn : the end
S11  O01. If that sent nothing, and it had bytes or FIN, or room was < 1460 and is no more : -> ACK
S12  not on : due := 0.  Else due = 0 or una changed : due := t + 1 s
O01  while sent < count and sent < window : -> ACK PSH with the next bytes, at most mss, and what window allows.
     ending, not fin, sent = count : -> FIN ACK, fin := 1
X01  not RST : -> RST with the number that it acknowledges, or, without ACK, RST ACK for all that it had
R01  t >= due <> 0, connections from the lowest : tries = 7 : used := 0.  Else tries + 1, due := t + 2^tries s.
     syn : -> SYN ACK. Else sent, fin := 0, O01, not on : due := 0
```

## 4. Test specifications

| | What | Expected |
|---|---|---|
| F01 | ARP, ping, UDP of 0, 1 and 1472 bytes, each with one byte wrong | the answer, or nothing |
| F02 | DHCP: all four ways, another server, broken options | as U03 to U05 |
| F03 | TCP: open, send, end; two at a time; five; another port | F, the fifth refused |
| F04 | a full window, a window of 0, half a segment taken | nothing is lost |
| F05 | no acknowledgement: SYN, data and FIN again, seven times | then it is over |
| F06 | a segment twice, too early, acknowledged twice | the bytes once |

Goes on the same, nothing too much, and broken values: as in [the README](README.md). Moments: data not acknowledged, data that waits for a window, an end not acknowledged.

## 5. Comparison with the code

X as in section 2.

Simplifications: one guest with one address. No options of IP, no pieces, no congestion control, no window scaling. Segments out of order are not kept, they
have to come again. An RST counts with any number.

## 6. Decisions

`tools/ethernet_user.py` is a router to the Internet, but in the time of the host: no two runs are the same. It does not return data on port 7. This one is for
tests and for first steps without any tool.
