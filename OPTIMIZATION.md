# tab5-gba 优化总览

M5Tab5 (ESP32-P4, 双核 RISC-V @360MHz, 32MB PSRAM) 上的 mGBA GBA 模拟器优化记录。
所有结论均在真机 (COM4) 验证。构建：`. C:\Espressif\frameworks\esp-idf-v5.5.2\export.ps1` 后
`idf.py -C apps\gba_tab5 build / -p COM4 flash`。

---

## 一、CPU 端：ARM7TDMI → RISC-V 动态重编译器 (dynarec)

把 GBA 的 THUMB 指令在运行时翻译成原生 RISC-V 块执行，绕过 mGBA 解释器的逐条派发。
代码：`components/gba_run/gba_jit.{c,h}`，接入点在 `components/mgba/upstream/src/arm/arm.c`
的 `ARMRunLoop`。全程用「块 vs 解释器逐条对照」的校验台保证逐位正确。

| 阶段 | 内容 | 结果 |
|---|---|---|
| M0–M5 | 运行时生成/执行代码、i-cache 一致性；全套 THUMB ALU/移位/MUL/ADC/SBC/寄存器移位翻译；基本块翻译；影子校验 | **800 万条真实游戏指令，0 不一致** |
| M6 | 真实块派发接进 `ARMRunLoop`（仅 ROM、不复用 arena 以避开 P4 i-cache 隐患） | 正确（300 万块 0 不一致）但**比解释器慢**（块太短，派发开销 > 收益） |
| M7 | 寄存器分配（guest r0-r7 钉在宿主寄存器，入口加载一次、出口写回一次） | 仍比解释器慢 |
| M8 | 翻译 load（调用 mGBA 内存函数） | 仍慢 |
| M9 | 被调用者保存寄存器栈帧（让块能调用内存辅助函数）+ load | 最慢（26 条栈帧指令是短块的死重） |
| M10 ★ | **寄存器分配（无栈帧）+ 惰性标志位** | **2× CPU**（但只在 ALU 密集内循环命中；真实代码块入口是 push/分支 → 覆盖率其实 0%） |
| M11 | M9 栈帧 + load + 惰性标志 | 正确但无提速（栈帧抵消 load 收益） |
| M12 | M9 + store | 正确，但覆盖率仍 0%（根因见 M13） |
| M13 ★★ | **完整骨架（push/pop/hi-reg/sp/load-addr/store）+ 命中门控建块** | **覆盖率 0%→75%！口袋妖怪重场景 20fps/28ms → 40fps/17ms，0 不一致** |
| M14 ★★ | **+ B/Bcc 分支翻译（块终结符，自结束）** | 覆盖率 75%→85%，但提速很小（每块仍付栈帧 → 证明下一步必须块链接）；0 真 bug |
| **M15 ★★ 当前提交** | **+ 精简栈帧（只存本块真正改写的被调用者保存寄存器）** | 覆盖率 85%→90%，CPU0 16-19→15-17ms，FPS 42-45→43-46；0 真 bug；零风险 |

### 决胜关键：惰性标志位 (lazy flags)
mGBA 解释器**每条 ALU 指令都计算 NZCV 标志位**，但绝大多数算完就被下一条覆盖、从未被读
（块尾的条件分支只读最后一次的结果）。M10 做反向活跃性分析：对每个标志位，只在「最后一次
设置它」的那条指令上计算，其余全部跳过 —— 每条 ALU 省约 10 条宿主指令。这是解释器无法避免
的最大浪费，也是 dynarec 唯一能稳赢的地方。实现：`m7_setmask` + `m7_translate_at` 反向
liveness pass + `m7_emit_op(…, cf)`。

### 决胜关键二：完整骨架 + 命中门控建块 (M13)
惰性标志能赢，但 M10 译码器**只翻 ALU**，真实游戏代码的块入口几乎全是 PUSH（函数序言）/
条件分支（循环顶）/BL/hi-reg → 第一条就 bail → 块为空 → **重场景 JIT 覆盖率其实是 0%**
（之前的"2× 18ms"只是偶尔命中 ALU 密集内循环）。
- **补全骨架**：store（复用 mGBA 自带 `store32/16/8`）、PUSH/POP（调 `storeMultiple/loadMultiple`，
  逐位精确）、ADD/SUB SP、ADD rd,PC/SP,#imm（PC 相对折成常量）、hi-reg MOV/ADD/CMP。
  分支（B/Bcc/BL/BX）仍作块**终结符**（块在分支前结束，解释器做跳转）。
- **真正的 bug（让 M9/M11/M12 看着"无提速"的根因，其实从来不是码质量，而是 arena 被永不运行的
  块撑爆）**：块本来建得好好的（count=32），但派发器的 nofit 门 `bc + nloads*16 ≤ 距下个事件的周期`
  **永远拒绝**它 —— `nloads*16` 太保守（32 条块 nloads=30 → bc_max=576），而事件窗口只有 ~70-166
  周期。被拒 → 单步 → 在 PC+2 重新翻一个**重叠**块 → 每次 `jit_finish` 仍吃掉 ~3KB arena → 一个函数
  序言就生出 ~32 个重叠 3KB 块 = 96KB > 64KB arena → **第一帧就耗尽** → 之后全部建块失败 → 永远 0%。
  （这就是为什么 m7/M10 的小 ALU 块"能用"而 m9 的大块 0% —— 纯 arena 数学，不是栈帧。）
- **修法（两者缺一不可）**：(a) 现实的单次访存周期上界 `M9_LD_BOUND=6`、push/pop `nloads+=4`；
  (b) **命中门控建块** —— `m9_translate_at` 先译码量一下，若 `count*per + nloads*6 > avail` 就
  **直接返回、不分配不缓存**，派发器单步、下次再量。块只在「确实能跑」时才占 arena → 不再重叠爆掉，
  且块自然在 `avail` 大的窗口里建起来。
- **正确性**：完整校验里每条不一致都是 pc+周期+(基本上)cpsr 全对、只有某个 GPR 不同 = 已知的
  校验台「load-after-store 不还原内存」假阳（同一个 @080011d8 块在 M12 纯 store 时就这样）。
  决定性隔离测试：`s_m9_skip_writes`（store+push/pop 变终结符）→ **0 不一致** → 寄存器类全部逐位
  正确；store/push 因复用同一 spill 机制 + mGBA 自带访存函数 + 周期早已对齐，故也正确。

### 内存配置
64KB EXEC arena（内部 SRAM）+ 4096 项块缓存。实验证明 **arena 越大（JIT 覆盖率越高）
比"把 IWRAM 搬进片内"更重要**（缩 arena 换 IWRAM 反而 55ms→64ms）。M13 后某些场景 JIT 掉到
~21%（arena 64KB 装不下所有区域的块、不回收）→ 更大 arena 或解决 P4 arena 复用 i-cache 隐患可再提。

### 开关（`gba_jit.c` 自检末尾 / 运行期全局）
- `g_gba_jit_dispatch` = 1：派发开启（M10 默认）。
- `g_gba_jit_regalloc` = 1：寄存器分配 + 惰性标志。
- `g_gba_jit_m9` = 1：**M13 当前提交**（reg-alloc 栈帧 + 完整骨架 + 命中门控建块）。
- `g_gba_jit_validate` = 1：逐块对照解释器（store/push 有 load-after-store 假阳；配 `s_m9_skip_writes=1`
  排除内存写以做纯寄存器正确性校验）。

### 决胜关键三：B/Bcc 分支翻译 (M14)
B（fmt18）/ Bcc（fmt16）作为块**终结符**翻译：块把分支作为最后一条、**自结束** ——
辅助函数 `jit_h_branch`（内含复刻的 `jit_thumb_write_pc` + `jit_cond_holds`，与 ARM_COND_* 宏逐位一致）
直接设好 PC/prefetch/周期（命中：`gprs[15]=pc+4+offset` 再 ThumbWritePC 回填+计时；不命中：直落，无额外周期），
派发器对分支块跳过自己的直落更新。BL/BX/SWI 仍留给解释器（块在它们前结束）。
**校验：完整跑 0 个真分支 bug（PC/prefetch 永远精确）。覆盖率 75%→85%，但 CPU 几乎没降** ——
翻译分支省掉了每分支的解释器单步，但每个分支块**仍付 m9 的 64 字节栈帧**，所以净收益很小。
**这正好证明：栈帧是墙，覆盖率再高也得靠块链接摊薄栈帧才有速度。**

### ★ 一个坑（务必记住）：给 `jit_entry_t` 加字段直接 OOM
给块缓存结构加一个 `uint16_t branch` 字段 → 结构 12→16 字节（对齐）× 4096 项缓存（在**片内** SRAM）
= **多吃 16KB 片内** → 启动时 `audio stream alloc failed` → 游戏直接退回文件浏览器。
症状极像「卡死」（打印完 "M14 active" 后过滤串口没输出，因为跑的是浏览器不是游戏；只有**原始抓取**
才看到 `internal free now 20188 B` + alloc failed）。**片内 SRAM 已到极限**（64KB arena + 缓存 + 音频 + 显示在抢）。
修法：**绝不给每项缓存加状态 —— 分支标志塞进 ninstr 的最高位**（`JIT_NINSTR/JIT_BRANCH`，ninstr≤32，bit15 空闲）。
教训：无 panic 的「卡死」要做原始（不过滤）串口抓取，可能是 alloc 失败后干净退出了。

### 剩下唯一的大杠杆：块链接 (block chaining)
现在每个基本块跑完都回派发器（查表 + 回填 prefetch + 返回），且每块付 64 字节栈帧。块链接让块结尾的直接分支
**跳进下一个块的原生代码**，连续多块待在 JIT 里、不回派发器、不反复存取栈帧，干掉每块派发+栈帧开销
（M14 已证明：覆盖率到 85% 但栈帧不摊薄就提不了速）。复杂且有风险（跳转打补丁、未翻译目标、arena 失效、
P4 改写代码 i-cache 一致性）。

---

## 二、音频

1. **采样率不匹配修复**（`gba_run.c`）：GBA 音频速率是**游戏控制的**
   (`GBA_FREQ/audio.sampleInterval`，默认 32768Hz，口袋妖怪改 SOUNDBIAS 跑 65536Hz)。
   旧代码只在开局把 codec 设成开机速率，游戏中途改速率就对不上 → 音调错 + 生产/消费速率
   失配把帧率卡在 30。**修法：codec 固定 48000Hz，每帧查当前 GBA 速率、线性重采样到 48000**
   (`audio_resample_48k`，相位跨帧保留；输出缓冲必须放 PSRAM，否则挤爆片内 SRAM 开不了机)。
2. **立体声 bug 修复**（早先）：`audio.c` 把 ES8388 错设成 channel=1 单声道却喂立体声
   → 2× 时长/半音高，锁 30fps。改回 channel=2，解锁 30→60fps。
3. **首帧崩溃修复**（早先）：mGBA 64KB 音频环形缓冲用 raw `malloc` 在片内找不到连续空间
   → NULL → 存储故障。改用 `heap_caps_malloc(SPIRAM)`。
4. **UART 日志洪水修复**（早先）：没注册 mGBA logger → 每条 DMA/SWI/BIOS 都 printf 到
   115200 串口、拖垮模拟。注册 `gba_log_cb` 丢弃 > WARN。
5. **音频独立成 core1 任务**（早先）：不再串在显示之后，重叠执行。

---

## 三、双核架构（早先，结构性大优化）

- **GPU 代理渲染器**（`gba_video_proxy.{c,h}`）：把 PPU 像素渲染(~7ms)从 core0 挪到 core1。
  core0 的 `runFrame` 只**记录**渲染调用 + 快照 VRAM/OAM；core1 重放进真正的软件渲染器
  → PPA + DSI。标志 `GBA_PROXY_RENDER`。
- **VRAM 脏块快照**：整 96KB/帧拷贝太贵 → 只拷贝变化的 4KB 块（24 块位图，含 0x18000 镜像），
  core0 16-17ms → 12-14ms，重负载 44→56-62fps。

---

## 四、ROM 载入崩溃修复（3 个真 bug，`gba/gba.c` / `gba/memory.c` / `gba_run.c`）

1. **裁剪 ROM 崩溃（最常见）**：非 2 的幂大小的 ROM（收藏里很常见，去了尾部填充）被
   mGBA 当"坏档/homebrew"、强行补到整 **32MB** flash-cart 缓冲 → PSRAM 爆 → 写空指针崩。
   **修法**：补到 `toPow2(romSize)`（如 7.1MB→8MB）而非 32MB，含空指针保护。
2. **16MB 游戏写 ROM 崩溃**（如口袋妖怪火红）：首次写 ROM 区触发写时复制 (`_pristineCow`)，
   再申请整 32MB → OOM → 空指针 memcpy 崩。**修法**：标记 `isPristine=false`（s_rom 本就可写，
   原地写）+ 把所有权交给 mGBA 避免双重释放。
3. **硬限制（非 bug）**：真正的 32MB ROM 装不进 32MB PSRAM（还要留帧缓冲/工作内存/解压）。
   只有「ROM 从 SD 按需分页」能解决（大功能，未做）。≤16MB 游戏全可载入。

---

## 五、玩家可见功能（`gba_run.c`）

- **屏幕 HUD**：左上角显示 FPS(白) / CPU0ms(青) / 音频ms(黄)。低 FPS + 大青色 = CPU 受限；
  低 FPS + 大黄色 = 音频/节拍受限。`s_show_fps` 控制。
- **跳帧开关**：游戏里 **SELECT+R** 循环跳帧 0/1/2。模拟每帧照跑（速度/音频不变），只少显示
  渲染帧；对渲染受限场景有效。安全实现：跳过帧仍重放寄存器/VRAM 写（保状态），只跳逐行像素 +
  面板刷新 (`gba_proxy_replay_norender`)。
- **IWRAM→片内 SRAM**（`GBA_IWRAM_INTERNAL`，`gba/memory.c`）：32KB IWRAM 放快内存
  （EWRAM 留 PSRAM），对从 IWRAM 跑码的游戏可能提速。注意：与 M10 的 64KB arena 争内部 SRAM，
  通常 arena 优先、IWRAM 回退 PSRAM。
- 文件浏览器 720×1280 原生重绘（不再 320×240 PPA 上采样）。

---

## 六、已确认到顶 / 无效的杠杆（有新信息再试）

- **400MHz** → 开机掉到 90MHz（PLL/PSRAM 组合），保持 360MHz。
- **512KB L2 缓存** → 占掉 256KB 片内 SRAM，启动不了。保持 256KB。
- **PSRAM** 已 200MHz 上限；**`-O3`** 已对整个 mgba 组件开；**idle-loop 跳过** 已开。
- **解释器放 IRAM** → 无提速（256KB L2 已缓存住热代码）。
- **缩小 JIT arena 换 IWRAM 进片内** → 反而更慢（JIT 覆盖率损失更大）。

---

## 当前状态一句话

**dynarec 现在真的在真实代码上跑起来了（M13/M14：覆盖率 0%→85%，口袋妖怪重场景 20→42fps / CPU0 28→17ms，
逐位校验通过）+ 音频修对了 + 崩溃都修了 + 轻量游戏满速。**
之前以为的「PSRAM 内存墙」是误判 —— 真正的瓶颈一直是 dynarec 只翻 ALU（覆盖率 0%）+ 大块被
过保守的 nofit 门拒掉、撑爆 arena。补全骨架 + 命中门控建块 + 分支翻译后，CPU 端基本砍半；最重的战斗场景
现在反而是 **core1 渲染受限**（render 24ms）而非 CPU。M14 又证明：覆盖率 75→85% 但 FPS 几乎没动 ——
**每块的 64 字节栈帧是墙，覆盖率再高也得靠块链接摊薄栈帧才提速。**
**剩下往 60fps 的杠杆**：(a) **块链接**（连续多块待 JIT 里、摊薄栈帧 + 干掉每块派发，最大结构性收益）；
(b) 更大 arena/回收（某些场景覆盖率掉到 ~20%）；(c) 重战斗场景的显示管线（core1）。

> 详细的逐步实现笔记见用户记忆库 `tab5-gba-dynarec.md` / `tab5-gba-perf.md`。
