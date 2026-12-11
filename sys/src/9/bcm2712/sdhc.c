/*
 * bcm2712 sd host controllers: sdio1 (sd card), sdio2 (wifi)
 *
 * Copyright © 2012,2019 Richard Miller <r.miller@acm.org>
 *
 * adapted from emmc.c - the two should really be merged
 */

#include "u.h"
#include "../port/lib.h"
#include "../port/error.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/sd.h"

#define AONGPIO	((u32int*)(VIRTIO+0x1517c00))
#define PINCTRL	((u32int*)(VIRTIO+0x1504100))
#define GIO	((u32int*)(VIRTIO+0x1508500))

enum {
	Extfreq		= 200*Mhz,

	IRQsdio1	= 32+273,
	IRQsdio2	= 32+274,

	CfgCtrl		= 0x00>>2,
		SdcdNTestEn	= 1<<31,
		SdcdNTestLev	= 1<<30,
	CfgPinsel	= 0x44>>2,
		PinselMask	= 3,
		PinselSd	= 1<<1,

	GpioIovddSel	= 3,	/* aon gpios */
	GpioSdPwrOn	= 4,

	GioData		= 0x04>>2,
	GioIodir	= 0x08>>2,	/* 1 = input */
	GpioWlOn	= 28,
};

enum {
	/* Controller registers */
	SDMAaddr		= 0x00>>2,
	Blksizecnt		= 0x04>>2,
	Arg1			= 0x08>>2,
	Cmdtm			= 0x0c>>2,
	Resp0			= 0x10>>2,
	Resp1			= 0x14>>2,
	Resp2			= 0x18>>2,
	Resp3			= 0x1c>>2,
	Data			= 0x20>>2,
	Status			= 0x24>>2,
	Control0		= 0x28>>2,
	Control1		= 0x2c>>2,
	Interrupt		= 0x30>>2,
	Irptmask		= 0x34>>2,
	Irpten			= 0x38>>2,
	Control2		= 0x3c>>2,
	Capability		= 0x40>>2,
	Forceirpt		= 0x50>>2,
	Dmadesc			= 0x58>>2,
	Boottimeout		= 0x70>>2,
	Dbgsel			= 0x74>>2,
	Exrdfifocfg		= 0x80>>2,
	Exrdfifoen		= 0x84>>2,
	Tunestep		= 0x88>>2,
	Tunestepsstd		= 0x8c>>2,
	Tunestepsddr		= 0x90>>2,
	Spiintspt		= 0xf0>>2,
	Slotisrver		= 0xfc>>2,

	/* Control0 */
	Busvoltage		= 7<<9,
		V1_8		= 5<<9,
		V3_0		= 6<<9,
		V3_3		= 7<<9,
	Buspower		= 1<<8,
	Dwidth8			= 1<<5,
	Dmaselect		= 3<<3,
		DmaSDMA		= 0<<3,
		DmaADMA1	= 1<<3,
		DmaADMA2	= 2<<3,
	Hispeed			= 1<<2,
	Dwidth4			= 1<<1,
	Dwidth1			= 0<<1,
	DwidthMask		= Dwidth4|Dwidth8,
	LED			= 1<<0,

	/* Control1 */
	Srstdata		= 1<<26,	/* reset data circuit */
	Srstcmd			= 1<<25,	/* reset command circuit */
	Srsthc			= 1<<24,	/* reset complete host controller */
	Datatoshift		= 16,		/* data timeout unit exponent */
		DTO		= 14,		/* data timeout exponent (guesswork) */
	Datatomask		= 0xF0000,
	Clkfreq8shift		= 8,		/* SD clock base divider LSBs */
	Clkfreq8mask		= 0xFF00,
	Clkfreqms2shift		= 6,		/* SD clock base divider MSBs */
	Clkfreqms2mask		= 0xC0,
	Clkgendiv		= 0<<5,		/* SD clock divided */
	Clkgenprog		= 1<<5,		/* SD clock programmable */
	Clken			= 1<<2,		/* SD clock enable */
	Clkstable		= 1<<1,	
	Clkintlen		= 1<<0,		/* enable internal EMMC clocks */

	/* Cmdtm */
	Indexshift		= 24,
	Suspend			= 1<<22,
	Resume			= 2<<22,
	Abort			= 3<<22,
	Isdata			= 1<<21,
	Ixchken			= 1<<20,
	Crcchken		= 1<<19,
	Respmask		= 3<<16,
	Respnone		= 0<<16,
	Resp136			= 1<<16,
	Resp48			= 2<<16,
	Resp48busy		= 3<<16,
	Multiblock		= 1<<5,
	Host2card		= 0<<4,
	Card2host		= 1<<4,
	Autocmd12		= 1<<2,
	Autocmd23		= 2<<2,
	Blkcnten		= 1<<1,
	Dmaen			= 1<<0,

	/* Interrupt */
	Admaerr		= 1<<25,
	Acmderr		= 1<<24,
	Denderr		= 1<<22,
	Dcrcerr		= 1<<21,
	Dtoerr		= 1<<20,
	Cbaderr		= 1<<19,
	Cenderr		= 1<<18,
	Ccrcerr		= 1<<17,
	Ctoerr		= 1<<16,
	Err		= 1<<15,
	Cardintr	= 1<<8,
	Cardinsert	= 1<<6,		/* not in Broadcom datasheet */
	Readrdy		= 1<<5,
	Writerdy	= 1<<4,
	Dmaintr		= 1<<3,
	Datadone	= 1<<1,
	Cmddone		= 1<<0,

	/* Status */
	Bufread		= 1<<11,	/* not in Broadcom datasheet */
	Bufwrite	= 1<<10,	/* not in Broadcom datasheet */
	Readtrans	= 1<<9,
	Writetrans	= 1<<8,
	Datactive	= 1<<2,
	Datinhibit	= 1<<1,
	Cmdinhibit	= 1<<0,
};

/*
 * ADMA2 descriptor
 *	See SD Host Controller Simplified Specification Version 2.00
 */

typedef struct Adma Adma;
struct Adma {
	u32int	desc;
	u32int	addr;
};

enum {
	/* desc fields */
	Valid		= 1<<0,
	End			= 1<<1,
	Int			= 1<<2,
	Nop			= 0<<4,
	Tran		= 2<<4,
	Link		= 3<<4,
	OLength		= 16,
	/* maximum value for Length field */
	Maxdma		= ((1<<16) - 4),
};

typedef struct Ctlr Ctlr;
struct Ctlr {
	uvlong	pa;		/* host regs; cfg at pa+0x400 */
	u32int	*regs;
	u32int	*cfg;
	int	irq;
	void	(*power)(Ctlr*);
	Rendez	r;
	ulong	extclk;
	Adma	*dma;
	uintptr	busdram;
};

static void sdhcinterrupt(Ureg*, void*);

static void
WR(Ctlr *ctlr, int reg, u32int val)
{
	coherence();
	ctlr->regs[reg] = val;
}

static uint
clkdiv(uint d)
{
	uint v;

	assert(d < 1<<10);
	v = (d << Clkfreq8shift) & Clkfreq8mask;
	v |= ((d >> 8) << Clkfreqms2shift) & Clkfreqms2mask;
	return v;
}

static Adma*
dmaalloc(Ctlr *ctlr, void *addr, int len)
{
	int n;
	uintptr a;
	Adma *adma, *p;

	a = (uintptr)addr;
	n = (len + Maxdma-1) / Maxdma;
	adma = sdmalloc(n * sizeof(Adma));
	for(p = adma; len > 0; p++){
		p->desc = Valid | Tran;
		if(n == 1)
			p->desc |= len<<OLength | End | Int;
		else
			p->desc |= Maxdma<<OLength;
		if(PADDR(a) + Maxdma > 0x100000000ULL)
			panic("sdhc: dma buffer %#p above 4GB", PADDR(a));
		p->addr = ctlr->busdram + (PADDR(a) - PHYSDRAM);
		a += Maxdma;
		len -= Maxdma;
		n--;
	}
	cachedwbse(adma, (char*)p - (char*)adma);
	return adma;
}

static void
sdhcclk(Ctlr *ctlr, uint freq)
{
	u32int *r = ctlr->regs;
	uint div;
	int i;

	ctlr->cfg[CfgPinsel] = (ctlr->cfg[CfgPinsel] & ~PinselMask) | PinselSd;
	div = ctlr->extclk / (freq<<1);
	if(ctlr->extclk / (div<<1) > freq)
		div++;
	WR(ctlr, Control1, clkdiv(div) |
		DTO<<Datatoshift | Clkgendiv | Clken | Clkintlen);
	for(i = 0; i < 1000; i++){
		delay(1);
		if(r[Control1] & Clkstable)
			break;
	}
	if(i == 1000)
		print("sdhc: can't set clock to %ud\n", freq);
}

static void
sdhcbus(SDio *io, int width, int speed)
{
	Ctlr *ctlr = io->aux;
	u32int *r = ctlr->regs;

	switch(width){
	case 1:
		WR(ctlr, Control0, (r[Control0] & ~DwidthMask) | Dwidth1);
		break;
	case 4:
		WR(ctlr, Control0, (r[Control0] & ~DwidthMask) | Dwidth4);
		break;
	case 8:
		WR(ctlr, Control0, (r[Control0] & ~DwidthMask) | Dwidth8);
		break;
	}

	if(speed)
		sdhcclk(ctlr, speed);
}

static int
datadone(void *arg)
{
	Ctlr *ctlr = arg;

	return ctlr->regs[Interrupt] & (Datadone|Err);
}

/* power cycle the card at 3.3V: the firmware may leave it in 1.8V mode */
static void
cardpower(Ctlr *ctlr)
{
	AONGPIO[2] &= ~(1<<GpioIovddSel | 1<<GpioSdPwrOn);
	AONGPIO[1] &= ~(1<<GpioSdPwrOn);
	coherence();
	delay(50);
	AONGPIO[1] &= ~(1<<GpioIovddSel);
	coherence();
	delay(10);
	AONGPIO[1] |= 1<<GpioSdPwrOn;
	coherence();
	delay(20);

	/* card detect is a gpio: force it */
	ctlr->cfg[CfgCtrl] = (ctlr->cfg[CfgCtrl] & ~SdcdNTestLev) | SdcdNTestEn;
}

/*
 * the pin registers moved between the c and d steppings.
 * fsel 0 = gpio, pull 0 = none, 2 = up
 */
typedef struct Pin Pin;
struct Pin {
	uchar	mr, mb, fsel;
	uchar	pr, pb, pull;
};

/* wl_on (gpio28), sd2 clk, cmd, d0-d3 (gpio30-35) */
static Pin c0pins[] = {
	{3, 4, 0, 9, 5, 0},
	{3, 6, 4, 9, 7, 0},
	{3, 7, 4, 9, 8, 2},
	{4, 0, 4, 9, 9, 2},
	{4, 1, 3, 9, 10, 2},
	{4, 2, 4, 9, 11, 2},
	{4, 3, 3, 9, 12, 2},
};
static Pin d0pins[] = {
	{2, 4, 0, 5, 10, 0},
	{2, 6, 1, 5, 12, 0},
	{2, 7, 1, 5, 13, 2},
	{3, 0, 1, 5, 14, 2},
	{3, 1, 1, 6, 0, 2},
	{3, 2, 1, 6, 1, 2},
	{3, 3, 1, 6, 2, 2},
};

static Pin*
wifipins(void)
{
	char *p;

	if((p = getconf("*pinctrl")) == nil)
		return nil;
	if(strcmp(p, "brcm,bcm2712d0-pinctrl") == 0)
		return d0pins;
	if(strcmp(p, "brcm,bcm2712c0-pinctrl") == 0
	|| strcmp(p, "brcm,bcm2712-pinctrl") == 0)
		return c0pins;
	return nil;
}

/* power cycle the wifi chip with wl_on */
static void
wifipower(Ctlr *ctlr)
{
	Pin *p, *e;

	p = wifipins();
	for(e = p + nelem(d0pins); p < e; p++){
		PINCTRL[p->mr] = (PINCTRL[p->mr] & ~(0xf<<4*p->mb)) | p->fsel<<4*p->mb;
		PINCTRL[p->pr] = (PINCTRL[p->pr] & ~(3<<2*p->pb)) | p->pull<<2*p->pb;
	}

	GIO[GioData] &= ~(1<<GpioWlOn);
	GIO[GioIodir] &= ~(1<<GpioWlOn);
	coherence();
	delay(20);
	GIO[GioData] |= 1<<GpioWlOn;
	coherence();
	delay(150);

	ctlr->cfg[CfgCtrl] = (ctlr->cfg[CfgCtrl] & ~SdcdNTestLev) | SdcdNTestEn;
}

static int
sdhcinit(SDio *io)
{
	Ctlr *ctlr = io->aux;
	u32int *r = ctlr->regs;

	ctlr->busdram = 0;
	ctlr->extclk = Extfreq;
	(*ctlr->power)(ctlr);
	WR(ctlr, Control1, Srsthc);
	delay(10);
	while(r[Control1] & Srsthc)
		;
	WR(ctlr, Control1, Srstdata);
	delay(10);
	WR(ctlr, Control1, 0);
	return 0;
}

static int
sdhcinquiry(SDio *io, char *inquiry, int inqlen)
{
	Ctlr *ctlr = io->aux;
	uint ver;

	ver = ctlr->regs[Slotisrver] >> 16;
	return snprint(inquiry, inqlen,
		"BCM SD Host Controller %2.2x Version %2.2x",
		ver&0xFF, ver>>8);
}

static void
sdhcenable(SDio *io)
{
	Ctlr *ctlr = io->aux;

	WR(ctlr, Control0, 0);
	delay(1);
	WR(ctlr, Control0, V3_3 | Buspower | Dwidth1 | DmaADMA2);
	WR(ctlr, Control1, 0);
	delay(1);
	sdhcclk(ctlr, 400000);
	WR(ctlr, Irpten, 0);
	WR(ctlr, Irptmask, ~(Cardintr|Dmaintr));
	WR(ctlr, Interrupt, ~0);
	intrenable(ctlr->irq, sdhcinterrupt, ctlr, BUSUNKNOWN, io->name);
}

static int
sdhccmd(SDio *io, SDiocmd *cmd, u32int arg, u32int *resp)
{
	Ctlr *ctlr = io->aux;
	u32int *r = ctlr->regs;
	u32int c;
	int i;
	ulong now;

	c = (u32int)cmd->index << Indexshift;
	switch(cmd->resp){
	case 0:
		c |= Respnone;
		break;
	case 1:
		if(cmd->busy){
			c |= Resp48busy | Ixchken | Crcchken;
			break;
		}
	default:
		c |= Resp48 | Ixchken | Crcchken;
		break;
	case 2:
		c |= Resp136 | Crcchken;
		break;
	case 3:
		c |= Resp48;
		break;
	}
	if(cmd->data){
		if(cmd->data & 1)
			c |= Isdata | Card2host | Dmaen;
		else
			c |= Isdata | Host2card | Dmaen;
		if(cmd->data > 2)
			c |= Multiblock | Blkcnten;
	}

	if(r[Status] & Cmdinhibit){
		print("sdhccmd: need to reset Cmdinhibit intr %ux stat %ux\n",
			r[Interrupt], r[Status]);
		WR(ctlr, Control1, r[Control1] | Srstcmd);
		while(r[Control1] & Srstcmd)
			;
		while(r[Status] & Cmdinhibit)
			;
	}
	if((r[Status] & Datinhibit) &&
	   ((c & Isdata) || (c & Respmask) == Resp48busy)){
		print("sdhccmd: need to reset Datinhibit intr %ux stat %ux\n",
			r[Interrupt], r[Status]);
		WR(ctlr, Control1, r[Control1] | Srstdata);
		while(r[Control1] & Srstdata)
			;
		while(r[Status] & Datinhibit)
			;
	}
	WR(ctlr, Arg1, arg);
	if((i = (r[Interrupt] & ~Cardintr)) != 0){
		if(i != Cardinsert)
			print("sdhc: before command, intr was %ux\n", i);
		WR(ctlr, Interrupt, i);
	}
	WR(ctlr, Cmdtm, c);
	now = MACHP(0)->ticks;
	while(((i=r[Interrupt])&(Cmddone|Err)) == 0)
		if(MACHP(0)->ticks - now > HZ)
			break;
	if((i&(Cmddone|Err)) != Cmddone){
		if((i&~(Err|Cardintr)) != Ctoerr)
			print("sdhc: %s cmd %ux arg %ux error intr %ux stat %ux\n",
				cmd->name, c, arg, i, r[Status]);
		WR(ctlr, Interrupt, i);
		if(r[Status]&Cmdinhibit){
			WR(ctlr, Control1, r[Control1]|Srstcmd);
			while(r[Control1]&Srstcmd)
				;
		}
		error(Eio);
	}
	WR(ctlr, Interrupt, i & ~(Datadone|Readrdy|Writerdy));
	switch(c & Respmask){
	case Resp136:
		resp[0] = r[Resp0]<<8;
		resp[1] = r[Resp0]>>24 | r[Resp1]<<8;
		resp[2] = r[Resp1]>>24 | r[Resp2]<<8;
		resp[3] = r[Resp2]>>24 | r[Resp3]<<8;
		break;
	case Resp48:
	case Resp48busy:
		resp[0] = r[Resp0];
		break;
	case Respnone:
		resp[0] = 0;
		break;
	}
	if((c & Respmask) == Resp48busy){
		WR(ctlr, Irpten, r[Irpten]|Datadone|Err);
		tsleep(&ctlr->r, datadone, ctlr, 3000);
		i = r[Interrupt];
		if((i & Datadone) == 0)
			print("sdhcio: no Datadone after %s\n", cmd->name);
		if(i & Err)
			print("sdhcio: %s error interrupt %ux\n",
				cmd->name, r[Interrupt]);
		WR(ctlr, Interrupt, i);
	}
	return 0;
}

static void
sdhciosetup(SDio *io, int write, void *buf, int bsize, int bcount)
{
	Ctlr *ctlr = io->aux;
	int len;

	len = bsize * bcount;
	assert(((uintptr)buf&3) == 0);
	assert((len&3) == 0);
	assert(bsize <= 2048);
	WR(ctlr, Blksizecnt, bcount<<16 | bsize);
	if(ctlr->dma)
		sdfree(ctlr->dma);
	ctlr->dma = dmaalloc(ctlr, buf, len);
	if(write)
		cachedwbse(buf, len);
	else
		cachedwbinvse(buf, len);
	WR(ctlr, Dmadesc, ctlr->busdram + (PADDR(ctlr->dma) - PHYSDRAM));
}

static void
sdhcio(SDio *io, int write, uchar *buf, int len)
{
	Ctlr *ctlr = io->aux;
	u32int *r = ctlr->regs;
	int i;

	WR(ctlr, Irpten, r[Irpten] | Datadone|Err);
	tsleep(&ctlr->r, datadone, ctlr, 3000);
	WR(ctlr, Irpten, r[Irpten] & ~(Datadone|Err));
	i = r[Interrupt];
	if((i & (Datadone|Err)) != Datadone){
		print("sdhc: %s error intr %ux stat %ux\n",
			write? "write" : "read", i, r[Status]);
		WR(ctlr, Interrupt, i);
		error(Eio);
	}
	WR(ctlr, Interrupt, i);
	if(!write)
		cachedinvse(buf, len);
}

static void
sdhcinterrupt(Ureg*, void *arg)
{
	Ctlr *ctlr = arg;
	u32int *r = ctlr->regs;
	int i;

	i = r[Interrupt];
	if(i&(Datadone|Err))
		wakeup(&ctlr->r);
	WR(ctlr, Irpten, r[Irpten] & ~i);
}

static void
sdhcled(SDio*, int on)
{
	okay(on);
}

static Ctlr sdio1 = {
	.pa = 0x1000fff000ULL,
	.irq = IRQsdio1,
	.power = cardpower,
};

static Ctlr sdio2 = {
	.pa = 0x1001100000ULL,
	.irq = IRQsdio2,
	.power = wifipower,
};

void
sdhclink(void)
{
	static SDio io[2];
	static Ctlr *ctlr[2] = { &sdio1, &sdio2 };
	int i, n;

	n = wifipins() != nil ? 2 : 1;
	for(i = 0; i < n; i++){
		ctlr[i]->regs = vmap(ctlr[i]->pa, 0x800);
		ctlr[i]->cfg = ctlr[i]->regs + 0x400/4;
		io[i].name = "sdhc";
		io[i].init = sdhcinit;
		io[i].enable = sdhcenable;
		io[i].inquiry = sdhcinquiry;
		io[i].cmd = sdhccmd;
		io[i].iosetup = sdhciosetup;
		io[i].io = sdhcio;
		io[i].bus = sdhcbus;
		io[i].led = sdhcled;
		io[i].aux = ctlr[i];
		addmmcio(&io[i]);
	}
}
