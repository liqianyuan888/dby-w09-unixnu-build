// Replace only the failed address generator's logging block.
// Slot 1 is the native static address, 14 bytes before slot 3.
.text
    mov w19, w0
    cmp w0, #103
    b.ne done
    ldur w10, [x22, #-14]
    ldurh w11, [x22, #-10]
    orr x9, x10, x11, lsl #32
    and w8, w10, #0xc0
    cmp w8, #192
    b.ne done
    cmp x9, #192
    b.eq done
    add x12, x9, #1
    tbnz x12, #48, done
    str w10, [x22]
    strh w11, [x22, #4]
    mov w19, wzr
    nop
done:
    b .+40  // 0x20f81c -> original epilogue at 0x20f844
