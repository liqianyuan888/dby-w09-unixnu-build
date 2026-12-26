/* DBY-W09 · 蓝牙板级包 · 板级参数唯一来源（BT-S1：只自检，不碰硬件）。
 *
 * 取值全部来自原厂 DTBO / dmesg 的实测确认（本轮规格给定），本包**不再查证、不做推导**。
 * 出处标注约定：
 *   DT  <节点/属性名>      原厂 device tree / DTBO 里的节点或属性
 *   dmesg <行内特征>       原厂内核启动日志里那一行
 *   spec <原文>            本轮任务规格里的原话（没有 DT/dmesg 细节可引时用这个）
 * 唯一的派生量是「GCC 基址 + 偏移」这一种加法，算式写在注释里；其余数字原样照抄。
 *
 * 本步（BT-S1）只打印：package/DbyBluetooth.cpp 不写寄存器、不开时钟、不拉 GPIO、不读 SMMU。
 */
#ifndef DBY_W09_BT_BOARD_H
#define DBY_W09_BT_BOARD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus

/* 自检入口：kernel 启动流程可调用的纯打印函数（package/DbyBluetooth.cpp）。
 * 本步不注册 IOKit provider：归档由 defconfig 的 -force_load 送进内核，不需要驱动匹配也能链接；
 * 后续步骤把调用点接到 boot 胶水里即可（见 DbyBluetooth.cpp 顶部的接线说明）。 */
extern "C" void dby_bt_probe(void);

/* 任务里把自检入口叫 DBYBT_PROBE；这里的实体名是 C 链接的 dby_bt_probe。 */
#define DBYBT_PROBE dby_bt_probe

namespace dbybt {

/* ------------------------------------------------------------------ *
 * 1. UART：QUPv3 SE6（serial@998000）
 * ------------------------------------------------------------------ */
struct Uart {
	uintptr_t seBase;       /* SE 寄存器块 */
	uintptr_t wrapperBase;  /* GENI SE wrapper（qup） */
	unsigned gicSpi;        /* GIC SPI 号（DT interrupts 里的 607） */
	unsigned virq;          /* Linux/原厂 dmesg 视角的 virq 639 = SPI 607 + 32 */
	unsigned smmuSid;       /* SMMU StreamID */
	unsigned index;         /* SE 序号 6 */
};

/* DT   qupv3_0_se6  节点 reg = <0x00998000 ...>   （serial@998000）
 * DT   qupv3_0_geni_se 节点 reg = <0x009c0000 ...> （geniqup@9c0000）
 * DT   interrupts = <GIC_SPI 607 ...>；iommus = <&apps_smmu 0x5a3 ...>
 * dmesg qcom_geni_serial 0x998000 那一行；virq=639、sid=0x5a3 同轮打印 */
static constexpr Uart kUart = {
	0x00998000u,
	0x009c0000u,
	607u,
	639u,
	0x5a3u,
	6u,
};

/* ------------------------------------------------------------------ *
 * 2. 引脚：四根 UART 线（pinctrl 的 qupv3_se6_* 组）
 * ------------------------------------------------------------------ */
enum PinBias : uint8_t { kNoPull = 0, kPullDown = 1, kPullUp = 2 };

struct Pin {
	uint8_t gpio;
	PinBias bias;
	const char *role;
};

/* DT   qupv3_se6_cts / _rfr / _tx / _rx 四组 pinctrl 的 bias 值
 * 原厂 DT 的 qupv3_se6_* 偏置：CTS bias-disable、RFR bias-pull-down、TX bias-pull-up、
 *      RX bias-disable（bt-dt-facts/REPORT.md 第 26 项）。QCA6390 bootstrap 只要求 RFR 下拉；
 *      RX 原先按 spec 写成 pull-down，与 DT 不符，2026-12-07 按 DT 改为无偏置。
 * 引脚号 16/17/18/19 来自 DT pins = "gpio16..19"（同一组注释里）。 */
static constexpr Pin kPins[] = {
	{16u, kNoPull,   "cts"},  /* GPIO16 CTS：no-pull */
	{17u, kPullDown, "rfr"},  /* GPIO17 RFR：pull-down（bootstrap） */
	{18u, kPullUp,   "tx"},   /* GPIO18 TX ：pull-up */
	{19u, kNoPull,   "rx"},   /* GPIO19 RX ：no-pull（DT bias-disable） */
};

/* ------------------------------------------------------------------ *
 * 3. 使能脚：BT_EN / SW_CTRL（本步只记录，不拉）
 * ------------------------------------------------------------------ */
struct GpioLine {
	uint8_t gpio;
	uintptr_t tlmmBase;   /* TLMM tile 基址；0 = 本轮规格没给，步骤 3 从 DT 补 */
	bool activeHigh;
	const char *role;
};

/* DT   tlmm NORTH tile（0x0F900000）下的 bt_en 脚 → GPIO21，ACTIVE_HIGH
 * dmesg 蓝牙使能行（bt_en gpio21）
 * DT   sw_ctrl 脚 → GPIO124（tile 基址本轮规格未给，留 0，步骤 3 补） */
static constexpr GpioLine kBtEnable = {21u,  0x0F900000u, true, "bt_en"};
static constexpr GpioLine kSwCtrl   = {124u, 0u,          true, "sw_ctrl"};

/* ------------------------------------------------------------------ *
 * 4. 使能时序（dmesg 实测）
 * ------------------------------------------------------------------ */
struct Timing {
	unsigned downHoldMs;  /* 拉低 BT_EN 保持 */
	unsigned settleMs;    /* 拉高 BT_EN 之后的稳定等待 */
};

/* dmesg 使能时序：拉低 100ms → 开时钟 → 拉高 → 等 60ms */
static constexpr Timing kTiming = {100u, 60u};

/* ------------------------------------------------------------------ *
 * 5. 供电：RPMh rail（本步只记录）
 * ------------------------------------------------------------------ */
struct Rail {
	const char *name;         /* DT regulator 节点里的 rail 名 */
	const char *resource;     /* RPMh 资源（SMPS/LDO） */
	unsigned minUv;
	unsigned maxUv;
};

/* DT   rpmh-regulator 的 regulator 子节点名
 * spec vdd-aon/dig = smpa6 950mV；vdd-rfa1 = smpa5 1900mV；vdd-rfa2 = smpc8 1350mV；
 *      vdd-asd = ldoa16 3024000-3304000uV
 * 注：vdd-aon 与 vdd-dig 两条 rail 名在规格里是同一条 SMPS（smpa6 950mV），这里拆成两行，
 *     步骤 1（供电）要按 DT 的 regulator 节点逐条核对是否确实共用。 */
static constexpr Rail kRails[] = {
	{"vdd-aon",  "smpa6",  950000u,  950000u},
	{"vdd-dig",  "smpa6",  950000u,  950000u},
	{"vdd-rfa1", "smpa5",  1900000u, 1900000u},
	{"vdd-rfa2", "smpc8",  1350000u, 1350000u},
	{"vdd-asd",  "ldoa16", 3024000u, 3304000u},
};

/* 自检行只打印这四条资源，用下标而不是名字查找，避免同名/同资源写法把行打歪。 */
static constexpr size_t kRailAonDig = 0;   /* smpa6  950 mV  */
static constexpr size_t kRailRfa1   = 2;   /* smpa5  1900 mV */
static constexpr size_t kRailRfa2   = 3;   /* smpc8  1350 mV */
static constexpr size_t kRailAsd    = 4;   /* ldoa16 3024..3304 mV */

/* ------------------------------------------------------------------ *
 * 6. 时钟：GCC SE6 RCG → 48 MHz（本步只记录，不开）
 * ------------------------------------------------------------------ */
struct ClockPlan {
	uintptr_t gccBase;        /* GCC 基址 */
	uintptr_t rcgAbs;         /* RCG CMD 寄存器绝对地址 = gccBase + 0x17730 */
	uint32_t targetHz;        /* 目标频率 48 MHz */
	uint32_t m, n, d;         /* M/N/D 分频值 */
	uint32_t cfgClearMask;    /* CFG = (CFG & ~mask) | cfgSet */
	uint32_t cfgSet;
	uint32_t cmdUpdateBit;    /* CMD |= 2（update request） */
	uint32_t cmdPollBit;      /* CMD |= 1 后轮询该位清零（update done） */
	uintptr_t branchCbcrRel;  /* SE6 branch CBCR 偏移 0x1772C */
	uintptr_t voteRel;        /* UART 时钟投票寄存器偏移 0x52008 */
	uint32_t voteSe6Bit;      /* bit16：SE6 */
	uint32_t voteCoreBit;     /* bit8 ：UART core */
	uint32_t voteCore2xBit;   /* bit9 ：UART core_2x */
	uintptr_t gpll0Rel;       /* GPLL0 偏移 0x52018 */
	uint32_t gpll0Bit;        /* bit0 */
};

/* DT   gcc: clock-controller@100000 → 基址 0x00100000（dmesg gcc 那一行同值）
 * DT   RCG SE6 的寄存器块 0x17730/34/38/3C/40（CMD/M/N/D/CFG），相对 GCC base：
 *      绝对 0x00117730 = 0x00100000 + 0x17730 —— 自检行里要打印的 rcg=0x117730 就是这个地址。
 * dmesg 48 MHz 那一行（M=4 N=0xFFEA D=0xFFE6；CFG 清 0x371F 置 0x2601；
 *      CMD|=2 起更新、CMD|=1 后轮询清零、CMD&=~2 收尾）
 * 投票位：0x52008 的 bit16（SE6）+ bit8（UART core）+ bit9（core_2x）；GPLL0 0x52018 bit0。
 * 注：0x1772C / 0x52008 / 0x52018 都按「相对 GCC base」记（与 RCG 同一套寻址），步骤 2 开时钟
 *     前先回读一次地址再动写，这里只记录不执行。 */
static constexpr ClockPlan kClock = {
	0x00100000u,                 /* gccBase */
	0x00117730u,                 /* rcgAbs = 0x00100000 + 0x17730 */
	48000000u,                   /* targetHz */
	4u,                          /* M */
	0x0000FFEAu,                 /* N */
	0x0000FFE6u,                 /* D */
	0x0000371Fu,                 /* cfgClearMask */
	0x00002601u,                 /* cfgSet */
	2u,                          /* cmdUpdateBit */
	1u,                          /* cmdPollBit */
	0x0001772Cu,                 /* branchCbcrRel */
	0x00052008u,                 /* voteRel */
	16u,                         /* voteSe6Bit */
	8u,                          /* voteCoreBit */
	9u,                          /* voteCore2xBit */
	0x00052018u,                 /* gpll0Rel */
	0u,                          /* gpll0Bit */
};

/* ------------------------------------------------------------------ *
 * 7. 固件与波特率（本步只记录）
 * ------------------------------------------------------------------ */
struct Firmware {
	const char *ramPatch;     /* TLV patch 文件名 */
	const char *nvm;          /* NVM 文件名 */
	uint32_t socType;         /* btqca 的 soc type 枚举 */
	uint32_t baudDefault;
	uint32_t baudFallback[2];
	size_t baudFallbackCount;
};

/* spec 固件 htbtfw20.tlv / htnv20.bin；soc_type QCA_QCA6390 = 8；
 *      默认 3200000 baud，回退 3.0M / 4.0M
 * DT   /vendor/etc/firmware 下这两个文件是本板 vendor 分区里实际存在的名字（原厂 DTBO 的
 *      bt 节点 firmware-name 属性同名）。 */
static constexpr Firmware kFirmware = {
	"htbtfw20.tlv",
	"htnv20.bin",
	8u,
	3200000u,
	{3000000u, 4000000u},
	2u,
};

}  /* namespace dbybt */

#endif /* __cplusplus */

#endif /* DBY_W09_BT_BOARD_H */
