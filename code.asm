
.include "m328pdef.inc"

.def temp       = r16
.def temp2      = r17
.def flags      = r18
.def err        = r19
.def lastErr    = r20
.def spdRm      = r21        ; Right motor speed
.def spdLm      = r22        ; Left motor speed
.def parkMode   = r23
.def lineCount  = r24
.def ready      = r25

.def lineLatch  = r14
.def debounce   = r15
.def prevData   = r13

.equ BASESPD        = 90
.equ BOOSTSPD       = 110
.equ CORRECT        = 45
.equ SHARPSPD       = 100
.equ ROTSPD         = 100
.equ CENTERMID      = 55

.equ PARK_BASESPD   = 45
.equ PARK_BOOSTSPD  = 55
.equ PARK_CORRECT   = 25
.equ PARK_SHARPSPD  = 55
.equ PARK_ROTSPD    = 60
.equ PARK_CENTERMID = 25

.equ MARK_DEBOUNCE  = 2

.org 0x0000
rjmp RESET

RESET:
    ldi temp, HIGH(RAMEND)
    out SPH, temp
    ldi temp, LOW(RAMEND)
    out SPL, temp

; D2, D3, D4 line sensors input
    cbi DDRD, 2
    cbi DDRD, 3
    cbi DDRD, 4

; enable pullups
    sbi PORTD, 2
    sbi PORTD, 3
    sbi PORTD, 4

; D12 IR receiver input
    cbi DDRB, 4
    sbi PORTB, 4

; D5 D6 D7 outputs
    sbi DDRD, 5
    sbi DDRD, 6
    sbi DDRD, 7

; D9 D10 D11 D13 outputs
    sbi DDRB, 1
    sbi DDRB, 2
    sbi DDRB, 3
    sbi DDRB, 5

; LED off
    cbi PORTB, 5

; Timer0 PWM D5 OC0B
    ldi temp, (1<<WGM00)|(1<<WGM01)|(1<<COM0B1)
    out TCCR0A, temp
    ldi temp, (1<<CS01)
    out TCCR0B, temp

; Timer1 PWM D9 OC1A 8-bit fast PWM
    ldi temp, (1<<COM1A1)|(1<<WGM10)
    sts TCCR1A, temp
    ldi temp, (1<<WGM12)|(1<<CS11)
    sts TCCR1B, temp

; clear variables
    clr lastErr
    clr parkMode
    clr lineCount
    clr ready
    clr lineLatch
    clr debounce

; save initial D12 state
    in temp, PINB
    andi temp, (1<<PB4)
    mov prevData, temp

MAIN:
    clr flags

; set flag when pin is LOW (BLACK)
    sbis PIND, 2
    ori flags, 0b001
    sbis PIND, 3
    ori flags, 0b010
    sbis PIND, 4
    ori flags, 0b100

    rcall UPDATE_PARK_MODE
    rcall CHECK_IR_TRIGGER

    cpi flags, 0b001
    breq ERR_N2
    cpi flags, 0b011
    breq ERR_N1
    cpi flags, 0b010
    breq ERR_0
    cpi flags, 0b110
    breq ERR_P1
    cpi flags, 0b100
    breq ERR_P2
    cpi flags, 0b111
    breq ERR_0

; unknown pattern use last error
    mov err, lastErr
    rjmp CONTROL

ERR_N2:
    ldi err, 0xFE
    rjmp SAVEERR
ERR_N1:
    ldi err, 0xFF
    rjmp SAVEERR
ERR_0:
    clr err
    rjmp SAVEERR
ERR_P1:
    ldi err, 1
    rjmp SAVEERR
ERR_P2:
    ldi err, 2

SAVEERR:
    mov lastErr, err

CONTROL:
    cpi err, 0
    breq CASE0
    cpi err, 0xFF
    breq CASE_N1
    cpi err, 1
    breq CASE_P1
    cpi err, 0xFE
    breq CASE_N2
    cpi err, 2
    breq CASE_P2
    rjmp LOSTCHECK

CASE0:
    sbrc flags, 1
    rjmp BOOST_FWD
    tst parkMode
    brne CASE0_PARK
    ldi temp, BASESPD
    rcall FORWARD
    rjmp LOSTCHECK

CASE0_PARK:
    ldi temp, PARK_BASESPD
    rcall FORWARD
    rjmp LOSTCHECK

BOOST_FWD:
    tst parkMode
    brne BOOST_PARK
    ldi temp, BOOSTSPD
    rcall FORWARD
    rjmp LOSTCHECK

BOOST_PARK:
    ldi temp, PARK_BOOSTSPD
    rcall FORWARD
    rjmp LOSTCHECK

CASE_N1:
    rcall LEFTSOFT
    rjmp LOSTCHECK

CASE_P1:
    rcall RIGHTSOFT
    rjmp LOSTCHECK

CASE_N2:
    rcall LEFTSHARP
    rjmp LOSTCHECK

CASE_P2:
    rcall RIGHTSHARP
    rjmp LOSTCHECK

LOSTCHECK:
    tst flags
    breq LOST_DO_RECOVERY
    rjmp MAIN

LOST_DO_RECOVERY:
    sbrc lastErr, 7
    rjmp DO_ROTLEFT
    rjmp DO_ROTRIGHT

DO_ROTLEFT:
    rcall ROTLEFT
    rjmp MAIN

DO_ROTRIGHT:
    rcall ROTRIGHT
    rjmp MAIN

; 1st all-black marker parkMode ON, 3rd marker parkMode OFF
UPDATE_PARK_MODE:
    cpi ready, 1
    breq UPM_READY
    cpi flags, 0b111
    breq UPM_DONE
    ldi ready, 1
    rjmp UPM_DONE

UPM_READY:
    cpi flags, 0b111
    breq UPM_MARKER_BLACK
    rjmp UPM_MARKER_NOTBLACK

UPM_MARKER_BLACK:
    tst lineLatch
    brne UPM_DONE
    inc debounce
    mov temp, debounce
    cpi temp, MARK_DEBOUNCE
    brlo UPM_DONE
    clr debounce
    ldi temp, 1
    mov lineLatch, temp
    inc lineCount
    cpi lineCount, 1
    brne UPM_CHECK_EXIT

; parking mode ON
    ldi parkMode, 1
    sbi PORTB, 5
    rjmp UPM_DONE

UPM_CHECK_EXIT:
    cpi lineCount, 3
    brne UPM_DONE

; parking mode OFF
    clr parkMode
    clr lineCount
    cbi PORTB, 5
    rjmp UPM_DONE

UPM_MARKER_NOTBLACK:
    clr lineLatch
    clr debounce

UPM_DONE:
    ret

; detects LOW to HIGH edge on D12, triggers park only when parkMode=1
CHECK_IR_TRIGGER:
    tst parkMode
    breq SAVE_IR_STATE
    in temp, PINB
    andi temp, (1<<PB4)
    tst prevData
    brne SAVE_IR_STATE
    cpi temp, (1<<PB4)
    brne SAVE_IR_STATE
    rcall PARK_SEQUENCE

SAVE_IR_STATE:
    in temp, PINB
    andi temp, (1<<PB4)
    mov prevData, temp
    ret

; spdRm = right motor PWM, spdLm = left motor PWM
APPLY_PWM:
    out OCR0B, spdRm
    clr temp2
    sts OCR1AH, temp2
    sts OCR1AL, spdLm
    ret

; both motors forward
FORWARD:
    sbi PORTD, 6
    cbi PORTD, 7
    sbi PORTB, 2
    cbi PORTB, 3
    mov spdRm, temp
    mov spdLm, temp
    rcall APPLY_PWM
    ret

; right faster left slower
LEFTSOFT:
    tst parkMode
    brne LEFTSOFT_PARK
    sbrc flags, 1
    rjmp LSMID
    ldi spdRm, BASESPD
    ldi spdLm, CORRECT
    rjmp LEFTSOFT_GO

LSMID:
    ldi spdRm, BASESPD
    ldi spdLm, CENTERMID
    rjmp LEFTSOFT_GO

LEFTSOFT_PARK:
    sbrc flags, 1
    rjmp LSMID_PARK
    ldi spdRm, PARK_BASESPD
    ldi spdLm, PARK_CORRECT
    rjmp LEFTSOFT_GO

LSMID_PARK:
    ldi spdRm, PARK_BASESPD
    ldi spdLm, PARK_CENTERMID

LEFTSOFT_GO:
    sbi PORTD, 6
    cbi PORTD, 7
    sbi PORTB, 2
    cbi PORTB, 3
    rcall APPLY_PWM
    ret

; left faster right slower
RIGHTSOFT:
    tst parkMode
    brne RIGHTSOFT_PARK
    sbrc flags, 1
    rjmp RSMID
    ldi spdRm, CORRECT
    ldi spdLm, BASESPD
    rjmp RIGHTSOFT_GO

RSMID:
    ldi spdRm, CENTERMID
    ldi spdLm, BASESPD
    rjmp RIGHTSOFT_GO

RIGHTSOFT_PARK:
    sbrc flags, 1
    rjmp RSMID_PARK
    ldi spdRm, PARK_CORRECT
    ldi spdLm, PARK_BASESPD
    rjmp RIGHTSOFT_GO

RSMID_PARK:
    ldi spdRm, PARK_CENTERMID
    ldi spdLm, PARK_BASESPD

RIGHTSOFT_GO:
    sbi PORTD, 6
    cbi PORTD, 7
    sbi PORTB, 2
    cbi PORTB, 3
    rcall APPLY_PWM
    ret

; right fast left slow
LEFTSHARP:
    sbi PORTD, 6
    cbi PORTD, 7
    sbi PORTB, 2
    cbi PORTB, 3
    tst parkMode
    brne LEFTSHARP_PARK
    ldi spdRm, SHARPSPD
    ldi spdLm, CORRECT
    rcall APPLY_PWM
    ret

LEFTSHARP_PARK:
    ldi spdRm, PARK_SHARPSPD
    ldi spdLm, PARK_CORRECT
    rcall APPLY_PWM
    ret

; left fast right slow
RIGHTSHARP:
    sbi PORTD, 6
    cbi PORTD, 7
    sbi PORTB, 2
    cbi PORTB, 3
    tst parkMode
    brne RIGHTSHARP_PARK
    ldi spdRm, CORRECT
    ldi spdLm, SHARPSPD
    rcall APPLY_PWM
    ret

RIGHTSHARP_PARK:
    ldi spdRm, PARK_CORRECT
    ldi spdLm, PARK_SHARPSPD
    rcall APPLY_PWM
    ret

; right forward left reverse
ROTLEFT:
    sbi PORTD, 6
    cbi PORTD, 7
    cbi PORTB, 2
    sbi PORTB, 3
    tst parkMode
    brne ROTLEFT_PARK
    ldi spdRm, ROTSPD
    ldi spdLm, ROTSPD
    rcall APPLY_PWM
    ret

ROTLEFT_PARK:
    ldi spdRm, PARK_ROTSPD
    ldi spdLm, PARK_ROTSPD
    rcall APPLY_PWM
    ret

; right reverse left forward
ROTRIGHT:
    cbi PORTD, 6
    sbi PORTD, 7
    sbi PORTB, 2
    cbi PORTB, 3
    tst parkMode
    brne ROTRIGHT_PARK
    ldi spdRm, ROTSPD
    ldi spdLm, ROTSPD
    rcall APPLY_PWM
    ret

ROTRIGHT_PARK:
    ldi spdRm, PARK_ROTSPD
    ldi spdLm, PARK_ROTSPD
    rcall APPLY_PWM
    ret

PARK_SEQUENCE:
    rcall STOP_SHORT
    rcall FORWARD_SHORT
    rcall STOP_SHORT
    rcall TURN_LEFT_90
    rcall STOP_SHORT
    rcall REVERSE_LONG
    clr spdRm
    clr spdLm
    rcall APPLY_PWM
    rjmp END_PARK

; stop both motors
STOP_SHORT:
    clr spdRm
    clr spdLm
    rcall APPLY_PWM
    cbi PORTD, 6
    cbi PORTD, 7
    cbi PORTB, 2
    cbi PORTB, 3
    rcall DELAY_LONG
    ret

FORWARD_SHORT:
    sbi PORTD, 6
    cbi PORTD, 7
    sbi PORTB, 2
    cbi PORTB, 3
    ldi spdRm, 120
    ldi spdLm, 120
    rcall APPLY_PWM
    rcall DELAY_FORWARD_SHORT
    clr spdRm
    clr spdLm
    rcall APPLY_PWM
    ret

; right forward left reverse 90 degrees
TURN_LEFT_90:
    sbi PORTD, 6
    cbi PORTD, 7
    cbi PORTB, 2
    sbi PORTB, 3
    ldi spdRm, 120
    ldi spdLm, 120
    rcall APPLY_PWM
    rcall DELAY_TURN_90
    clr spdRm
    clr spdLm
    rcall APPLY_PWM
    ret

; right reverse left forward 90 degrees
TURN_RIGHT_90:
    cbi PORTD, 6
    sbi PORTD, 7
    sbi PORTB, 2
    cbi PORTB, 3
    ldi spdRm, 120
    ldi spdLm, 120
    rcall APPLY_PWM
    rcall DELAY_TURN_90
    clr spdRm
    clr spdLm
    rcall APPLY_PWM
    ret

; both motors reverse
REVERSE_LONG:
    cbi PORTD, 6
    sbi PORTD, 7
    cbi PORTB, 2
    sbi PORTB, 3
    ldi spdRm, 125
    ldi spdLm, 125
    rcall APPLY_PWM
    rcall DELAY_REVERSE_LONG
    clr spdRm
    clr spdLm
    rcall APPLY_PWM
    ret

; blink LED forever after parking done
END_PARK:
    sbi PORTB, 5
    rcall DELAY_LONG
    cbi PORTB, 5
    rcall DELAY_LONG
    rjmp END_PARK

DELAY_FORWARD_SHORT:
    ldi r24, 25
L1: ldi r25, 200
L2: ldi r26, 200
L3: dec r26
    brne L3
    dec r25
    brne L2
    dec r24
    brne L1
    ret

DELAY_REVERSE_LONG:
    ldi r24, 140
L4: ldi r25, 200
L5: ldi r26, 200
L6: dec r26
    brne L6
    dec r25
    brne L5
    dec r24
    brne L4
    ret

DELAY_TURN_90:
    ldi r24, 38
L7: ldi r25, 200
L8: ldi r26, 200
L9: dec r26
    brne L9
    dec r25
    brne L8
    dec r24
    brne L7
    ret

DELAY_LONG:
    ldi r24, 100
L10: ldi r25, 200
L11: ldi r26, 200
L12: dec r26
     brne L12
     dec r25
     brne L11
     dec r24
     brne L10
     ret