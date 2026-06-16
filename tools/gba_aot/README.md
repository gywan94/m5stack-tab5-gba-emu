# gba_aot — GBA → RV32 (ESP32-P4) AOT compiler

将 `.gba` ROM **静态编译**成能在 ESP32-P4（RV32IMAFC）上 **直接运行** 的
RV32 ELF —— 不需要 ARM 解释器，也不需要运行时 JIT。

输出 ELF 包含：

- 翻译后的 ARM/THUMB 指令（RV32 native code）
- 链接了一个最小化的 GBA HAL（IWRAM/EWRAM/VRAM/Palette/OAM 模拟）
- BIOS HLE stub（SWI handler）
- 嵌入 ROM blob 作为只读数据

## 状态

**第一版骨架**——能跑、能解析、能生成 ELF，但翻译层只实现了 ARM/THUMB
的一个 **核心子集**，距离跑通真实游戏还差：

- 所有 load/store 还没和 memory region decode 联调（HAL 框架已就绪）
- 完整的 ARM/THUMB 指令全集（特别是 THUMB 的 high-register 形式、banked
  register 切换、长分支 BL/BLX(1)）
- Cycle-accurate 时序（PPU/APU 帧 pacing、IRQ 调度）
- 自修改代码（SMC）检测与重翻译

## 架构

```
┌────────────────┐    ┌──────────────┐    ┌────────────┐    ┌─────────────┐
│ .gba ROM       │ →  │ ARM/THUMB    │ →  │ ARM → RV32 │ →  │ RV32 bytes  │
│ (rom.py)       │    │ decoder      │    │ translator │    │ (rv_emit.py)│
└────────────────┘    │ (arm_decode) │    │ (translate)│    └──────┬──────┘
                      └──────────────┘    └────────────┘           │
                                                                   ↓
                                                            ┌─────────────┐
                                                            │ ELF writer  │
                                                            │ (elf_writer)│
                                                            └──────┬──────┘
                                                                   ↓
                                                            ┌─────────────┐
                                                            │ game.elf    │
                                                            │ (含 HAL C   │
                                                            │  runtime)   │
                                                            └─────────────┘
```

### 模块布局

| 文件 | 作用 |
|------|------|
| `gba_aot/rom.py` | GBA ROM 解析（cart header、IRQ vectors、entry point） |
| `gba_aot/arm_decode.py` | ARM7TDMI + THUMB 指令解码（统一 IR `Insn`） |
| `gba_aot/rv_emit.py` | RV32IMC 指令编码 + 汇编/段管理 |
| `gba_aot/translate.py` | ARM/THUMB IR → RV32 字节码 |
| `gba_aot/bios_hle.py` | BIOS SWI handler（HLE stub） |
| `gba_aot/hal_c/runtime.c` | IWRAM/EWRAM/VRAM/IO region decode + load/store helpers + `hal_ppu_render` |
| `gba_aot/hal_c/main.c` | 顶层入口（状态初始化 + block dispatch） |
| `gba_aot/hal_c/hal.h` | HAL 公共接口（与 translate.py 偏移保持一致） |
| `gba_aot/hal_c/linker.ld` | RV32 链接脚本（IRAM/DRAM/PSRAM 布局） |
| `gba_aot/ppu_lib/` | 视频渲染：mGBA 软件渲染器参考（待 Phase 2 接入）+ 简化版 PPU（当前 `hal_ppu_render` 调用）。见 `ppu_lib/PPU_NOTES.md` |
| `gba_aot/elf_writer.py` | 手写 ELF32 writer（不依赖 gcc/ld） |
| `gba_aot/pipeline.py` | ROM → ELF 流水线 |
| `gba_aot/__main__.py` | CLI 入口 |
| `tests/test_arm_decode.py` | 指令解码单测 |
| `tests/test_ppu.py` | PPU 编译 + 渲染单测（驱动 `ppu_lib/Makefile test`） |

## 使用

```powershell
# 解码 + 列出会翻译的 block
python -m gba_aot path\to\game.gba --list --stats

# 编译成 ELF
python -m gba_aot path\to\game.gba -o game.elf --stats
```

## 内存模型

AOT 翻译的代码用一个 `gba_state_t` 结构模拟 ARM CPU 状态：

| 偏移 | 字段 | 备注 |
|------|------|------|
| 0..63 | r[16] | 16 个 32-bit 通用寄存器（ARM 视角） |
| 64 | cpsr | 当前程序状态寄存器 |
| 68 | halt | 运行时 halt 标志 |
| 72 | next_pc | block dispatch 用 |
| 76+ | banked | 5 个特权模式的 r13/r14/spsr + FIQ 的 r8..r12 |

RV32 代码的 a0 寄存器固定保存 state 指针。所有 guest 寄存器访问
都是 `lw a0, STATE_OFFSET_R + i*4` / `sw a0, ...`。

## 当前限制

- **子集翻译**：DP、MUL、LDR/STR、branch、MRS/MSR、SWI 已实现，但
  register-form shift、SPSR 切换、银行寄存器、THUMB high-register、
  长分支 BL(1)/BLX(1) 还是 placeholder
- **Memory helpers 还在 prototype**：LDM/STM 和 load/store 用了 stub
  helper，没真正接入 region decode
- **PPU/APU 是空白**：要真正跑出画面，需要把 mGBA 的
  `gba/renderers/video-software.c` 抽出来作为静态链接库
- **无 IRQ/cycle 时序**：当前 HAL 把游戏当成 batch-mode 跑，没有 IRQ
  调度和帧 pacing

## 下一步路线图

1. 补完 ARM/THUMB 全部指令的 RV32 翻译
2. 把 LDR/STR 接上 region decode（实测 LW/SW helper 的地址映射）
3. 接入 mGBA 的软件渲染器（PPU）作为静态链接库
4. 实现 frame pacing（用 `xTaskCreatePinnedToCore` + vblank IRQ）
5. SMC 检测 + 重翻译
6. ESP-IDF 集成：生成 ELF → 用 `riscv32-esp-elf-gcc` 链接 HAL → 烧写

## 测试

```powershell
python -m unittest discover -s tests -v
```

当前 10/10 通过。
