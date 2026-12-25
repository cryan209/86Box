.code16
.set B,0x340
start: cli
 xorw %ax,%ax
 movw %ax,%ds
 movw %ax,%es
 movw %ax,%ss
 movw $0x7c00,%sp
 sti
 movw $0x0208,%ax
 movw $(0x7e00),%bx
 movw $0x0002,%cx
 xorb %dh,%dh
 int $0x13
 jmp main
.org 510
.byte 0x55,0xaa
main:
 movw $(m_hi-start+0x7c00),%si
 call bios
# IRQ5 vector
 cli
 movw $(isr-start+0x7c00),0x34
 movw $0,0x36
 inb $0x21,%al
 andb $0xdf,%al
 outb %al,$0x21
 sti
# detect
 movw $(B+16),%dx
 movb $1,%al
 outb %al,%dx
 movb $0,%al
 outb %al,%dx
 movw $(B+2),%dx
 movb $2,%al
 outb %al,%dx
 inb %dx,%al
 andb $0xfe,%al
 cmpb $2,%al
 jne bad
 movb $0,%al
 outb %al,%dx
# peek STAT1
 movb $1,%al
 call putb
 movb $0,%al
 call putb
 movb $0,%al
 call putb
 movb $0xe0,%al
 call putb
 movb $0x80,%al
 call putb
 call getb
 cmpb $1,%al
 jne bad
 call getb
 call getb
 call getb
# firmware
 movb $0xf0,%al
 call putb
 movw $4096,%cx
1: movb %cl,%al
 call putb
 loop 1b
 movw $(B+2),%dx
 movb $0,%al
 outb %al,%dx
 movb $0x72,%al
 call putb
 call getb
 cmpb $0x32,%al
 jne bad
# irq 5, enable, SEND_INIT
 movw $(B+16),%dx
 movb $160,%al
 outb %al,%dx
 movw $(B+2),%dx
 movb $2,%al
 outb %al,%dx
 movb $0x11,%al
 call putb
 movw $12,%cx
1: movb $0,%al
 call putb
 loop 1b
 jmp wait1
bad: movb $'X',(m_res-start+0x7c00)
 jmp dial
wait1: xorw %cx,%cx
2: cmpb $0,(got-start+0x7c00)
 jne dial
 pushw %cx
 movw $200,%cx
3: loop 3b
 popw %cx
 loop 2b
dial:
# COM1 115200 8N1
 movw $0x3fb,%dx
 movb $0x83,%al
 outb %al,%dx
 movw $0x3f8,%dx
 movb $6,%al
 outb %al,%dx
 incw %dx
 movb $0,%al
 outb %al,%dx
 movw $0x3fb,%dx
 movb $3,%al
 outb %al,%dx
 incw %dx
 movb $3,%al
 outb %al,%dx
 movw $(m_dial-start+0x7c00),%si
 call ser
# wait for the T of CONNECT, then its CR
1: call serin
 cmpb $'C',%al
 jne 1b
1: call serin
 cmpb $'T',%al
 jne 1b
1: call serin
 cmpb $'\n',%al
 jne 1b
 movw $(m_res-start+0x7c00),%si
 call ser
 movw $(ver-start+0x7c00),%si
 call ser
 movw $(m_end-start+0x7c00),%si
 call ser
 movw $(m_ok-start+0x7c00),%si
 call bios
# echo what the far end sends
1: call serin
 call serout
 jmp 1b
putb: pushw %ax
 movw $(B+3),%dx
1: inb %dx,%al
 testb $1,%al
 jz 1b
 popw %ax
 movw $(B+1),%dx
 outb %al,%dx
 ret
getb: movw $(B+2),%dx
1: inb %dx,%al
 testb $1,%al
 jz 1b
 movw $(B),%dx
 inb %dx,%al
 ret
isr: pushw %ax
 pushw %bx
 pushw %cx
 pushw %dx
 pushw %ds
 xorw %ax,%ax
 movw %ax,%ds
 incb (nirq-start+0x7c00)
 movw $(B+2),%dx
 inb %dx,%al
 testb $1,%al
 jz 9f
 call getb
 cmpb $0x27,%al
 jne 9f
 call getb
 movb %al,%cl
 call getb
 movb %al,%ch
 call getb
 call getb
 call getb
 decw %cx
 movw $(ver-start+0x7c00),%bx
2: call getb
 cmpb $32,%al
 jb 3f
 cmpw $(ver-start+0x7c00+7),%bx
 jae 3f
 movb %al,(%bx)
 incw %bx
3: loop 2b
 movb $1,(got-start+0x7c00)
9: movb $0x20,%al
 outb %al,$0x20
 popw %ds
 popw %dx
 popw %cx
 popw %bx
 popw %ax
 iret
serout: pushw %ax
 movw $0x3fd,%dx
1: inb %dx,%al
 testb $0x20,%al
 jz 1b
 popw %ax
 movw $0x3f8,%dx
 outb %al,%dx
 ret
serin: movw $0x3fd,%dx
1: inb %dx,%al
 testb $1,%al
 jz 1b
 movw $0x3f8,%dx
 inb %dx,%al
 ret
ser: lodsb
 orb %al,%al
 jz 1f
 call serout
 jmp ser
1: ret
bios: lodsb
 orb %al,%al
 jz 1f
 movb $0x0e,%ah
 movw $7,%bx
 int $0x10
 jmp bios
1: ret
m_hi: .asciz "ISDN TEST\r\n"
m_ok: .asciz "SENT\r\n"
m_dial: .asciz "ATE0DT5551\r"
m_res: .asciz "=B1 in the guest, firmware "
m_end: .asciz ", by interrupt.\r\n"
ver: .fill 9,1,0
got: .byte 0
nirq: .byte 0
.org 4608
