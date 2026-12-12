# SPDX-License-Identifier: GPL-2.0-only
# Bank-scheduled LA streamer for the 8822B embedded CPU (MIPS16, little-endian), linked at 0x80000230.
#
# The LA ring (TXFF 0x20000..0x40000, 8 B/sample) is two 64 KiB banks. The CPU arms the ring, then
# for each bank, once the chip clock says the ADC has finished it (and is filling the other bank),
# ships it as four C2H data packets plus one trailer, all out bulk-IN EP 0x84 in order:
#
#   bank bytes [0, 128)        saved to DMEM before descriptor 0 overwrites [104, 128), and copied on to the
#                              trailer while packet 0 is in flight (no access to the bank then: the DMA has it)
#   chunk k (k = 0..3)         payload [128 + k*16352, +16352), its 24-byte RX descriptor written
#                              in place just before it (over the already-shipped tail of chunk k-1)
#   trailer                    RX SRAM 0x1000: descriptor (host-staged) + 128 B prefix + stamps
#   sentinel                   after shipping, the bank's last sample is overwritten with
#                              0xA5A5A5A5_5E47F1E1; the ADC must have replaced it by the next
#                              revolution, otherwise the host knows the bank tail was shipped early
#
# Timing is open-loop on REG 0x568 (us) in fifths of a microsecond, so bank periods are exact
# integers at every rate: period5 = 512 << rate. measured: the ring starts at TXFF 0x20000 within
# ~1 us of the arm write and the ADC clock does not drift against REG 0x568 (latime, 5 s).
# The host halts the CPU to stop; the only host register traffic while streaming is a gain change
# (stream88xx.cpp, live gain: one EP0 transfer per bank).
#
# Gapped mode (+0x24 = 1; for rates the link cannot carry continuously, e.g. on USB 2): every round
# arms the LA (the writer restarts at bank 0), waits one bank time + guard, stops the LA, and ships
# bank 0 while the writer is stopped. Banks are then complete but not contiguous.
#
# DMEM block at 0x80201000 (host-seeded fields marked *):
#   +0x00 magic 0x57535431 ("WST1")  +0x04 seq (banks shipped)   +0x08 state (1 = running)
#   +0x0C target5 (current bank)     +0x10 t_arm (us)           *+0x14 arm LA (0 = synthetic)
#  *+0x18 period5                   *+0x1C guard5               *+0x20 data descriptor word 0
#  *+0x24 gapped (1) / continuous (0)  *+0x28 us a request may stay pending before an RX DMA pulse (0: never)
#   +0x2C when the request in hand was written (us)             *+0x30 RX DMA pulses given (seeded 0)
#  *+0x34 skip5: a bank that would start more than this after due is skipped (fifths; 0: never)
#  *+0x38 banks skipped (seeded 0)
#  *+0x100, +0x140 bank 0 / 1 records: +0 bank CPU base, +4 + 8k {descriptor CPU addr, request}
#   +0x200 bank bytes [0, 128), on their way to the trailer
# Trailer payload (RX SRAM, CPU 0xb8701018): 128 B prefix, then ten words: seq, target5, start5, end5,
# RX DMA pulses given (+16, see TAKEN), when each of the four data packets was taken (+20..+32), banks skipped
# (+36) (fpvDROID's TrailerStamps layout).
        .set    noreorder
        .set    mips16

        .macro  LI32 reg, val
        lui     \reg, (((\val) + 0x8000) >> 16) & 0xffff
        addiu   \reg, ((\val) & 0xffff) - (((\val) & 0x8000) << 1)
        .endm

        # v0 = 5 * REG 0x568 (clobbers v1)
        .macro  NOW5
        lw      $3, 0x568($17)
        sll     $2, $3, 2
        addu    $2, $2, $3
        .endm

        # Write the C2H request in v0 (clobbers v1).
        .macro  REQUEST
        sw      $2, 0x294($17)
        lw      $3, 0x568($17)
        sw      $3, 0x2c($16)           # when the request was written (us)
        .endm

        # Wait for the engine to take the requested packet (clobbers v0, v1).
        #
        # The RX-DMA stall (FINDINGS): now and then the engine never takes a request (0x294 BIT16 stays
        # set). Switching the RX DMA enables in REG_CR (0x100 bits 1 and 3) off and on lets it go again,
        # with no restart: so a request still pending +0x28 us after it was written gets that pulse,
        # counted at +0x30, and the wait starts over. A limit of 0 waits for ever. The engine takes a
        # 16 KiB packet in 38..49 us at USB 3. The packet so freed comes with its own start twice; the
        # host puts it back together (stream88xx.cpp).
        .macro  TAKEN
99:     lw      $2, 0x294($17)
        lui     $3, 1
        and     $2, $3
        beqz    $2, 97f                 # taken: done
        lw      $3, 0x28($16)
        beqz    $3, 99b                 # no limit
        lw      $2, 0x568($17)
        lw      $3, 0x2c($16)
        subu    $2, $2, $3              # us waited so far
        lw      $3, 0x28($16)
        sltu    $2, $3
        btnez   99b                     # within the limit
        lbu     $2, 0x100($17)
        li      $3, 0xf5
        and     $3, $2
        sb      $3, 0x100($17)          # HCI_RXDMA_EN and RXDMA_EN off
        li      $3, 40
98:     addiu   $3, -1
        bnez    $3, 98b                 # ~10 us
        sb      $2, 0x100($17)          # and on again
        lw      $2, 0x30($16)
        addiu   $2, 1
        sw      $2, 0x30($16)           # pulses given
        lw      $3, 0x568($17)
        sw      $3, 0x2c($16)
        b       99b
97:
        .endm

        .macro  SEND
        REQUEST
        TAKEN
        .endm

        .text
        .globl  _start
_start:
        LI32    $16, 0x80201000         # s0 = DMEM state block
        lui     $17, 0xb864             # s1 = MAC registers (uncached)
        LI32    $7, 0x80201100          # a3 = bank 0 record
        LI32    $2, 0x57535431
        sw      $2, 0($16)
        li      $2, 0
        sw      $2, 4($16)              # seq = 0
        li      $2, 1
        sw      $2, 8($16)              # running
        lw      $2, 0x14($16)
        beqz    $2, 1f                  # synthetic: banks are host-filled, leave the LA stopped
        li      $3, 0xcb
        sb      $3, 0x7c0($17)          # arm: the ADC starts bank 0 now
1:      lw      $3, 0x568($17)
        sw      $3, 0x10($16)           # t_arm
        sll     $2, $3, 2
        addu    $2, $2, $3
        lw      $4, 0x18($16)
        addu    $2, $2, $4
        lw      $4, 0x1c($16)
        addu    $2, $2, $4
        sw      $2, 0x0c($16)           # target5 = 5 t_arm + period5 + guard5

bank:   lw      $3, 0x24($16)
        beqz    $3, 5f
        li      $3, 0xcb
        sb      $3, 0x7c0($17)          # gapped: arm, the writer restarts at bank 0
        NOW5
        lw      $4, 0x18($16)
        addu    $2, $2, $4
        lw      $4, 0x1c($16)
        addu    $2, $2, $4
        sw      $2, 0x0c($16)           # target5 = now5 + period5 + guard5
5:      lw      $5, 0x0c($16)           # a1 = target5
        # A bank that would start this late cannot go out whole before the ADC is back at its start (the host
        # sets the limit from the link's shipping time): not shipped. seq and the target move on, the count goes
        # in the trailer, and the next bank goes on time. Without this, after the host stopped reading the
        # program shipped every bank late until it had caught up, with the link's ~20 % headroom at 40 MS/s.
        # (After fpvDROID / Play RX.)
        lw      $3, 0x34($16)
        beqz    $3, 2f
        NOW5
        subu    $2, $2, $5              # how late it would start (fifths, signed)
        lw      $3, 0x34($16)
        slt     $3, $2                  # T = limit < late
        bteqz   2f
        lw      $2, 0x18($16)
        addu    $5, $5, $2
        sw      $5, 0x0c($16)           # target5 += period5
        lw      $2, 4($16)
        addiu   $2, 1
        sw      $2, 4($16)              # seq++
        lw      $2, 0x38($16)
        addiu   $2, 1
        sw      $2, 0x38($16)           # banks skipped
        li      $2, 0x40
        xor     $7, $2                  # other bank record (continuous only: gapped seeds skip5 = 0)
        b       5b
2:      NOW5
        subu    $2, $2, $5
        slti    $2, 0                   # T = now5 < target5
        btnez   2b
        addu    $4, $2, $5              # a0 = start5
        lw      $3, 0x24($16)
        beqz    $3, 6f
        li      $3, 0
        sb      $3, 0x7c0($17)          # gapped: stop the LA (bank 0 stays as captured)
6:
        LI32    $6, 0xb8701098          # a2 = trailer stamps
        lw      $2, 4($16)
        sw      $2, 0($6)               # seq
        sw      $5, 4($6)               # target5
        sw      $4, 8($6)               # start5

        lw      $4, 0($7)               # a0 = bank CPU base
        # The prefix to DMEM, unrolled: everything from here to packet 0's request delays every packet of the
        # bank. A store to DMEM is cheap, one to the trailer (RX SRAM) takes the bus: that copy waits for packet 0
        # to be in flight (below). MEASURED: the bank ships ~3 us sooner (177.5 -> 174.4 us mean at 40 MS/s).
        LI32    $6, 0x80201200          # a2 = the prefix's place in DMEM
        .set    off, 0
        .rept   32
        lw      $2, off($4)
        sw      $2, off($6)
        .set    off, off + 4
        .endr

        move    $4, $7
        addiu   $4, 4                   # a0 = &record.chunk[0]
        li      $5, 4
4:      lw      $6, 0($4)               # a2 = descriptor CPU address
        lw      $2, 0x20($16)
        sw      $2, 0($6)               # length | OWN
        li      $2, 0
        sw      $2, 4($6)
        sw      $2, 12($6)
        sw      $2, 16($6)
        sw      $2, 20($6)
        lui     $2, 0x1000
        sw      $2, 8($6)               # byte 11 = 0x10: C2H
        lw      $2, 4($4)
        REQUEST
        cmpi    $5, 4
        btnez   7f
        LI32    $6, 0x80201200          # packet 0 is in flight: the prefix on to the trailer meanwhile
        LI32    $3, 0xb8701018
        li      $5, 32
8:      lw      $2, 0($6)
        sw      $2, 0($3)
        addiu   $6, 4
        addiu   $3, 4
        addiu   $5, -1
        bnez    $5, 8b
        li      $5, 4
7:      TAKEN
        NOW5                            # when this packet was taken, for the host's deadline
        sll     $6, $5, 2               # a2 = 4 * packets left (4..1)
        LI32    $3, 0xb87010bc          # trailer stamps + 36
        subu    $3, $3, $6              # + 20 for packet 0 ... + 32 for packet 3
        sw      $2, 0($3)
        addiu   $4, 8
        addiu   $5, -1
        bnez    $5, 4b

        NOW5
        LI32    $6, 0xb8701098
        sw      $2, 12($6)              # end5
        lw      $2, 0x38($16)
        sw      $2, 36($6)              # banks skipped so far
        lw      $2, 0x30($16)
        sw      $2, 16($6)              # RX DMA pulses given so far (see TAKEN)
        lw      $6, 0($7)
        LI32    $2, 0xfff8
        addu    $6, $6, $2              # a2 = last sample of the bank
        LI32    $2, 0x5e47f1e1
        sw      $2, 0($6)
        LI32    $2, 0xa5a5a5a5
        sw      $2, 4($6)
        LI32    $2, 0x00011000          # trailer: RX SRAM 0x1000
        SEND

        lw      $2, 4($16)
        addiu   $2, 1
        sw      $2, 4($16)              # seq++
        lw      $2, 0x0c($16)
        lw      $3, 0x18($16)
        addu    $2, $2, $3
        sw      $2, 0x0c($16)           # target5 += period5
        lw      $2, 0x24($16)
        bnez    $2, bank                # gapped: always bank 0
        li      $2, 0x40
        xor     $7, $2                  # other bank record
        b       bank
        nop
