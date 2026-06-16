/* Copyright (c) 2013-2014 Jeffrey Pfau
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#include <mgba/internal/arm/arm.h>

#include <mgba/internal/arm/isa-arm.h>
#include <mgba/internal/arm/isa-inlines.h>
#include <mgba/internal/arm/isa-thumb.h>

void ARMSetPrivilegeMode(struct ARMCore* cpu, enum PrivilegeMode mode) {
	if (mode == cpu->privilegeMode) {
		// Not switching modes after all
		return;
	}

	enum RegisterBank newBank = ARMSelectBank(mode);
	enum RegisterBank oldBank = ARMSelectBank(cpu->privilegeMode);
	if (newBank != oldBank) {
		// Switch banked registers
		if (mode == MODE_FIQ || cpu->privilegeMode == MODE_FIQ) {
			int oldFIQBank = oldBank == BANK_FIQ;
			int newFIQBank = newBank == BANK_FIQ;
			cpu->bankedRegisters[oldFIQBank][2] = cpu->gprs[8];
			cpu->bankedRegisters[oldFIQBank][3] = cpu->gprs[9];
			cpu->bankedRegisters[oldFIQBank][4] = cpu->gprs[10];
			cpu->bankedRegisters[oldFIQBank][5] = cpu->gprs[11];
			cpu->bankedRegisters[oldFIQBank][6] = cpu->gprs[12];
			cpu->gprs[8] = cpu->bankedRegisters[newFIQBank][2];
			cpu->gprs[9] = cpu->bankedRegisters[newFIQBank][3];
			cpu->gprs[10] = cpu->bankedRegisters[newFIQBank][4];
			cpu->gprs[11] = cpu->bankedRegisters[newFIQBank][5];
			cpu->gprs[12] = cpu->bankedRegisters[newFIQBank][6];
		}
		cpu->bankedRegisters[oldBank][0] = cpu->gprs[ARM_SP];
		cpu->bankedRegisters[oldBank][1] = cpu->gprs[ARM_LR];
		cpu->gprs[ARM_SP] = cpu->bankedRegisters[newBank][0];
		cpu->gprs[ARM_LR] = cpu->bankedRegisters[newBank][1];

		cpu->bankedSPSRs[oldBank] = cpu->spsr.packed;
		cpu->spsr.packed = cpu->bankedSPSRs[newBank];
	}
	cpu->privilegeMode = mode;
}

void ARMInit(struct ARMCore* cpu) {
	memset(cpu->cp, 0, sizeof(cpu->cp));
	cpu->master->init(cpu, cpu->master);
	size_t i;
	for (i = 0; i < cpu->numComponents; ++i) {
		if (cpu->components[i] && cpu->components[i]->init) {
			cpu->components[i]->init(cpu, cpu->components[i]);
		}
	}
}

void ARMDeinit(struct ARMCore* cpu) {
	if (cpu->master->deinit) {
		cpu->master->deinit(cpu->master);
	}
	size_t i;
	for (i = 0; i < cpu->numComponents; ++i) {
		if (cpu->components[i] && cpu->components[i]->deinit) {
			cpu->components[i]->deinit(cpu->components[i]);
		}
	}
}

void ARMSetComponents(struct ARMCore* cpu, struct mCPUComponent* master, int extra, struct mCPUComponent** extras) {
	cpu->master = master;
	cpu->numComponents = extra;
	cpu->components = extras;
}

void ARMHotplugAttach(struct ARMCore* cpu, size_t slot) {
	if (slot >= cpu->numComponents) {
		return;
	}
	cpu->components[slot]->init(cpu, cpu->components[slot]);
}

void ARMHotplugDetach(struct ARMCore* cpu, size_t slot) {
	if (slot >= cpu->numComponents) {
		return;
	}
	cpu->components[slot]->deinit(cpu->components[slot]);
}

void ARMReset(struct ARMCore* cpu) {
	int i;
	for (i = 0; i < 16; ++i) {
		cpu->gprs[i] = 0;
	}
	for (i = 0; i < 6; ++i) {
		cpu->bankedRegisters[i][0] = 0;
		cpu->bankedRegisters[i][1] = 0;
		cpu->bankedRegisters[i][2] = 0;
		cpu->bankedRegisters[i][3] = 0;
		cpu->bankedRegisters[i][4] = 0;
		cpu->bankedRegisters[i][5] = 0;
		cpu->bankedRegisters[i][6] = 0;
		cpu->bankedSPSRs[i] = 0;
	}

	cpu->privilegeMode = MODE_SYSTEM;
	cpu->cpsr.packed = MODE_SYSTEM;
	cpu->spsr.packed = 0;

	cpu->shifterOperand = 0;
	cpu->shifterCarryOut = 0;

	cpu->executionMode = MODE_THUMB;
	_ARMSetMode(cpu, MODE_ARM);
	ARMWritePC(cpu);

	cpu->cycles = 0;
	cpu->nextEvent = 0;
	cpu->halted = 0;

	cpu->irqh.reset(cpu);
}

void ARMRaiseIRQ(struct ARMCore* cpu) {
	if (cpu->cpsr.i) {
		return;
	}
	union PSR cpsr = cpu->cpsr;
	int instructionWidth;
	if (cpu->executionMode == MODE_THUMB) {
		instructionWidth = WORD_SIZE_THUMB;
	} else {
		instructionWidth = WORD_SIZE_ARM;
	}
	ARMSetPrivilegeMode(cpu, MODE_IRQ);
	cpu->cpsr.priv = MODE_IRQ;
	cpu->gprs[ARM_LR] = cpu->gprs[ARM_PC] - instructionWidth + WORD_SIZE_ARM;
	cpu->gprs[ARM_PC] = BASE_IRQ;
	_ARMSetMode(cpu, MODE_ARM);
	cpu->cycles += ARMWritePC(cpu);
	cpu->spsr = cpsr;
	cpu->cpsr.i = 1;
	cpu->halted = 0;
}

void ARMRaiseSWI(struct ARMCore* cpu) {
	union PSR cpsr = cpu->cpsr;
	int instructionWidth;
	if (cpu->executionMode == MODE_THUMB) {
		instructionWidth = WORD_SIZE_THUMB;
	} else {
		instructionWidth = WORD_SIZE_ARM;
	}
	ARMSetPrivilegeMode(cpu, MODE_SUPERVISOR);
	cpu->cpsr.priv = MODE_SUPERVISOR;
	cpu->gprs[ARM_LR] = cpu->gprs[ARM_PC] - instructionWidth;
	cpu->gprs[ARM_PC] = BASE_SWI;
	_ARMSetMode(cpu, MODE_ARM);
	cpu->cycles += ARMWritePC(cpu);
	cpu->spsr = cpsr;
	cpu->cpsr.i = 1;
}

void ARMRaiseUndefined(struct ARMCore* cpu) {
	union PSR cpsr = cpu->cpsr;
	int instructionWidth;
	if (cpu->executionMode == MODE_THUMB) {
		instructionWidth = WORD_SIZE_THUMB;
	} else {
		instructionWidth = WORD_SIZE_ARM;
	}
	ARMSetPrivilegeMode(cpu, MODE_UNDEFINED);
	cpu->cpsr.priv = MODE_UNDEFINED;
	cpu->gprs[ARM_LR] = cpu->gprs[ARM_PC] - instructionWidth;
	cpu->gprs[ARM_PC] = BASE_UNDEF;
	_ARMSetMode(cpu, MODE_ARM);
	cpu->cycles += ARMWritePC(cpu);
	cpu->spsr = cpsr;
	cpu->cpsr.i = 1;
}

static const uint16_t conditionLut[16] = {
	0xF0F0, // EQ [-Z--]
	0x0F0F, // NE [-z--]
	0xCCCC, // CS [--C-]
	0x3333, // CC [--c-]
	0xFF00, // MI [N---]
	0x00FF, // PL [n---]
	0xAAAA, // VS [---V]
	0x5555, // VC [---v]
	0x0C0C, // HI [-zC-]
	0xF3F3, // LS [-Z--] || [--c-]
	0xAA55, // GE [N--V] || [n--v]
	0x55AA, // LT [N--v] || [n--V]
	0x0A05, // GT [Nz-V] || [nz-v]
	0xF5FA, // LE [-Z--] || [Nz-v] || [nz-V]
	0xFFFF, // AL [----]
	0x0000 // NV
};

static inline void ARMStep(struct ARMCore* cpu) {
	uint32_t opcode = cpu->prefetch[0];
	cpu->prefetch[0] = cpu->prefetch[1];
	cpu->gprs[ARM_PC] += WORD_SIZE_ARM;
	LOAD_32(cpu->prefetch[1], cpu->gprs[ARM_PC] & cpu->memory.activeMask, cpu->memory.activeRegion);

	unsigned condition = opcode >> 28;
	if (condition != 0xE) {
		unsigned flags = cpu->cpsr.flags >> 4;
		bool conditionMet = conditionLut[condition] & (1 << flags);
		if (!conditionMet) {
			cpu->cycles += ARM_PREFETCH_CYCLES;
			return;
		}
	}
	ARMInstruction instruction = _armTable[((opcode >> 16) & 0xFF0) | ((opcode >> 4) & 0x00F)];
	instruction(cpu, opcode);
}

/* tab5 dynarec hooks (defined in components/gba_run/gba_jit.c; resolved at link
 * time to avoid a component dependency cycle). */
extern int g_gba_jit_shadow;
extern void gba_jit_shadow_step(struct ARMCore* cpu, unsigned opcode, const int32_t* preg, unsigned precpsr);
extern int g_gba_jit_dispatch;
extern int gba_jit_thumb_dispatch(struct ARMCore* cpu);
extern int g_gba_jit_arm_dispatch;
extern int gba_jit_arm_dispatch(struct ARMCore* cpu);

/* tab5 lightweight profiler: instruction-category mix + memory-access region
 * histogram, to size the dynarec ceiling (how much is translatable ALU/branch
 * vs un-acceleratable PSRAM memory traffic). Gated by g_gba_prof. */
int g_gba_prof = 0;
unsigned g_prof_cat[4];    /* 0=ALU 1=load/store 2=branch 3=other */
unsigned g_prof_rgn[16];   /* memory accesses by region (address>>24) */
static void prof_thumb(unsigned o) {
	int cat;
	if ((o >> 13) <= 1)            cat = 0;             /* shift/addsub, mov/cmp/add/sub imm */
	else if ((o >> 10) == 0x10)    cat = 0;             /* 010000 ALU reg */
	else if ((o >> 10) == 0x11)    cat = 3;             /* 010001 hi-reg/BX */
	else if ((o >> 11) == 0x9)     cat = 1;             /* 01001 LDR PC-rel */
	else if ((o >> 12) == 0x5)     cat = 1;             /* 0101 ldst reg-off */
	else if ((o >> 13) == 0x3)     cat = 1;             /* 011 ldst imm-off */
	else if ((o >> 12) == 0x8)     cat = 1;             /* 1000 ldrh/strh */
	else if ((o >> 12) == 0x9)     cat = 1;             /* 1001 ldst SP-rel */
	else if ((o >> 12) == 0xA)     cat = 3;             /* 1010 add pc/sp */
	else if ((o >> 12) == 0xB)     cat = 1;             /* 1011 push/pop (+misc) */
	else if ((o >> 12) == 0xC)     cat = 1;             /* 1100 ldm/stm */
	else if ((o >> 12) == 0xD)     cat = 2;             /* 1101 cond branch/swi */
	else                           cat = 2;             /* 111 uncond branch/BL */
	g_prof_cat[cat]++;
}

static inline void ThumbStep(struct ARMCore* cpu) {
	uint32_t opcode = cpu->prefetch[0];
	cpu->prefetch[0] = cpu->prefetch[1];
	cpu->gprs[ARM_PC] += WORD_SIZE_THUMB;
	LOAD_16(cpu->prefetch[1], cpu->gprs[ARM_PC] & cpu->memory.activeMask, cpu->memory.activeRegion);
	ThumbInstruction instruction = _thumbTable[opcode >> 6];
	if (__builtin_expect(g_gba_prof, 0)) {
		prof_thumb(opcode);
	}
	if (__builtin_expect(g_gba_jit_shadow, 0)) {
		int32_t preg[8];
		unsigned precpsr = cpu->cpsr.packed;
		for (int i = 0; i < 8; ++i) preg[i] = cpu->gprs[i];
		instruction(cpu, opcode);
		gba_jit_shadow_step(cpu, opcode, preg, precpsr);
	} else {
		instruction(cpu, opcode);
	}
}

/* Run the THUMB interpreter for exactly `n` instructions (used by the dynarec's
 * block-vs-interpreter validation in gba_jit.c). */
void gba_jit_interp_steps(struct ARMCore* cpu, int n) {
	while (n-- > 0) {
		ThumbStep(cpu);
	}
}

void gba_jit_arm_interp_steps(struct ARMCore* cpu, int n) {
	while (n-- > 0) {
		ARMStep(cpu);
	}
}

/* BX rm for the ARM dynarec (M-A8): bit-exact with isa-arm.c's BX — switch mode
 * from rm[0], PC = rm & ~1, then refill the pipeline in the new mode. Called from
 * a JIT block as a terminator (block self-sets PC/mode; dispatcher skips fall-thru). */
void gba_jit_arm_bx(struct ARMCore* cpu, uint32_t rmval) {
	_ARMSetMode(cpu, rmval & 0x00000001);
	cpu->gprs[ARM_PC] = rmval & 0xFFFFFFFE;
	if (cpu->executionMode == MODE_THUMB) {
		cpu->cycles += ThumbWritePC(cpu);
	} else {
		cpu->cycles += ARMWritePC(cpu);
	}
}

void ARMRun(struct ARMCore* cpu) {
	while (cpu->cycles >= cpu->nextEvent) {
		cpu->irqh.processEvents(cpu);
	}
	if (cpu->executionMode == MODE_THUMB) {
		ThumbStep(cpu);
	} else {
		ARMStep(cpu);
	}
	while (cpu->cycles >= cpu->nextEvent) {
		cpu->irqh.processEvents(cpu);
	}
}

void ARMRunLoop(struct ARMCore* cpu) {
	if (cpu->executionMode == MODE_THUMB) {
		while (cpu->cycles < cpu->nextEvent) {
			/* Same cheap pre-check: only call the hook when PC is in JIT'd cart ROM. */
			if (g_gba_jit_dispatch && ((uint32_t)cpu->gprs[ARM_PC] >> 24) >= 0x08 &&
			    gba_jit_thumb_dispatch(cpu)) {
				continue;
			}
			ThumbStep(cpu);
		}
	} else {
		while (cpu->cycles < cpu->nextEvent) {
			/* Cheap inline region pre-check: only pay the dispatch-hook CALL when the
			 * PC is in a JIT'd region (cart ROM, 0x08+). IWRAM code (0x03) isn't JIT'd
			 * here, so skipping the call saves ~7ms/frame on ARM-IWRAM games (Yoshi).
			 * NOTE: if IWRAM-JIT (jit_in_rom incl. 0x03) is ever enabled, widen this. */
			if (g_gba_jit_arm_dispatch && ((uint32_t)cpu->gprs[ARM_PC] >> 24) >= 0x08 &&
			    gba_jit_arm_dispatch(cpu)) {
				continue;
			}
			ARMStep(cpu);
		}
	}
	cpu->irqh.processEvents(cpu);
}

void ARMRunFake(struct ARMCore* cpu, uint32_t opcode) {
	if (cpu->executionMode == MODE_ARM) {
		cpu->gprs[ARM_PC] -= WORD_SIZE_ARM;
	} else {
		cpu->gprs[ARM_PC] -= WORD_SIZE_THUMB;
	}
	cpu->prefetch[1] = cpu->prefetch[0];
	cpu->prefetch[0] = opcode;
}
