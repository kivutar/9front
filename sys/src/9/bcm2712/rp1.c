/*
 * RP1 i/o chip behind pcie2.  With pciex4_reset=0 in config.txt the
 * firmware leaves the link up, RP1's bars assigned and an outbound
 * window from cpu 0x1c_0000_0000 to pci 0x8000_0000.
 *
 * RP1 interrupts are msi-x writes to the mip, which raises
 * gic intid IRQmip0+n for vector n.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "rp1.h"

enum {
	Pcie2		= 0x1000120000ULL,
	RcCmd		= 0x04/4,
	RcBus		= 0x18/4,
	RcBar1Lo	= 0x402c/4,
	RcBar1Hi	= 0x4030/4,
	RcBar3Lo	= 0x403c/4,
	RcBar3Hi	= 0x4040/4,
	Status		= 0x4068/4,
		LinkUp		= 0x30,
	UbusBar1Lo	= 0x40ac/4,
	UbusBar1Hi	= 0x40b0/4,
	UbusBar3Lo	= 0x40bc/4,
	UbusBar3Hi	= 0x40c0/4,
	CfgData		= 0x8000/4,
	CfgIndex	= 0x9000/4,

	OutCpu		= 0x1c00000000ULL,
	OutPci		= 0x80000000,

	Mip0		= 0x1000130000ULL,
	MipPci		= 0xfffffff000ULL,
	MipCfgl		= 0x20/4,
	MipCfgh		= 0x30/4,
	MipMaskl	= 0x40/4,
	MipMaskh	= 0x50/4,
	MipVpuMaskl	= 0x60/4,
	MipVpuMaskh	= 0x70/4,

	Apbs		= 0x108000/4,
	MsixCfg		= 0x8/4,
		MsixEnable	= 1<<0,
		MsixIack	= 1<<2,
		MsixIackEn	= 1<<3,
	RegSet		= 0x800/4,
	RegClr		= 0xc00/4,
};

static u32int *rp1, *msix;

static void
mipinit(u32int *pcie)
{
	u32int *mip;

	mip = (u32int*)(VIRTIO1 + (Mip0 - 0x1000000000ULL));
	mip[MipMaskl] = 0;
	mip[MipMaskh] = 0;
	mip[MipVpuMaskl] = ~0;
	mip[MipVpuMaskh] = ~0;
	mip[MipCfgl] = ~0;	/* edge */
	mip[MipCfgh] = ~0;

	/* inbound: pci MipPci (4K) -> mip registers */
	pcie[UbusBar1Hi] = Mip0>>32;
	pcie[UbusBar1Lo] = (u32int)Mip0 | 1;
	pcie[RcBar1Hi] = MipPci>>32;
	pcie[RcBar1Lo] = (u32int)MipPci | 0x1c;
	coherence();
}

static void
msixinit(u32int *cfg)
{
	u32int c, tab;
	int i, n;

	for(c = cfg[0x34/4] & 0xfc; c != 0; c = cfg[c/4]>>8 & 0xfc)
		if((cfg[c/4] & 0xff) == 0x11)
			break;
	if(c == 0)
		return;
	n = (cfg[c/4]>>16 & 0x7ff) + 1;
	tab = cfg[c/4 + 1];
	msix = vmap(OutCpu + (cfg[0x10/4 + (tab & 7)] & ~0xf) - OutPci + (tab & ~7), n*16);
	if(msix == nil)
		return;
	for(i = 0; i < n; i++){
		msix[i*4+3] = 1;	/* masked */
		msix[i*4+0] = (u32int)MipPci;
		msix[i*4+1] = MipPci>>32;
		msix[i*4+2] = i;
	}
	coherence();
	cfg[c/4] = (cfg[c/4] & ~(1<<30)) | 1<<31;
}

int
rp1irq(int n, int level)
{
	if(msix == nil)
		return -1;
	rp1[Apbs + (level ? RegSet : RegClr) + MsixCfg + n] = MsixIackEn;
	rp1[Apbs + RegSet + MsixCfg + n] = MsixEnable;
	msix[n*4+3] = 0;
	coherence();
	return IRQmip0 + n;
}

void
rp1iack(int n)
{
	rp1[Apbs + RegSet + MsixCfg + n] = MsixIack;
}

u32int*
rp1regs(void)
{
	static int done;
	u32int *pcie, *op;
	int i, j;

	if(done)
		return rp1;
	done = 1;
	pcie = vmap(Pcie2, 0x10000);
	if(pcie == nil || (pcie[Status] & LinkUp) != LinkUp)
		return nil;
	pcie[RcBus] = (pcie[RcBus] & 0xff000000) | 0x010100;
	pcie[RcCmd] |= 6;
	pcie[CfgIndex] = 1<<20;		/* bus 1 */
	coherence();
	pcie[CfgData + 1] |= 6;
	rp1 = vmap(OutCpu + (pcie[CfgData + 0x14/4] & ~0xf) - OutPci, Rp1Size);
	if(rp1 == nil)
		return nil;

	/* stop the firmware's usb controllers before changing the inbound window */
	for(j = 0; j < 2; j++){
		op = rp1 + (Rp1Usb0 + j*Rp1UsbSize)/4;
		op += (op[0] & 0xff)/4;
		op[0] &= ~1;
		for(i = 0; i < 100 && (op[1] & 1) == 0; i++)
			delay(1);
	}

	/* inbound: pci Rp1Dma -> ram 0, 64GB */
	pcie[UbusBar3Hi] = 0;
	pcie[UbusBar3Lo] = 1;
	pcie[RcBar3Hi] = Rp1Dma>>32;
	pcie[RcBar3Lo] = (u32int)Rp1Dma | 0x15;
	coherence();

	mipinit(pcie);
	msixinit(&pcie[CfgData]);
	return rp1;
}
