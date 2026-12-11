/*
 * hdmi0 audio on the bcm2712, on top of the firmware's video:
 * 44100Hz stereo as iec958 subframes, fed to the mai fifo
 * by a dma40 channel going round a ring of periods.
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/error.h"
#include "../port/audioif.h"

enum {
	Nper		= 4,
	Perframes	= 192*4,	/* period, in iec958 blocks of 192 frames */
	Nframe		= Nper*Perframes,

	/* hd */
	MaiCtl		= 0x10/4,
		Reset		= 1<<0,
		Errorf		= 1<<1,
		Errore		= 1<<2,
		Enable		= 1<<3,
		Flush		= 1<<9,
		Chalign		= 1<<13,
		Wholsmp		= 1<<12,
		Dlate		= 1<<15,
	MaiThr		= 0x14/4,
	MaiFmt		= 0x18/4,
	MaiData		= 0x1c,
	MaiSmp		= 0x20/4,

	/* hdmi */
	MaiChmap	= 0xa4/4,
	MaiConfig	= 0xa8/4,
	AudioPacket	= 0xc0/4,
	RamPacketCfg	= 0xc4/4,
	RamPacketSts	= 0xcc/4,
	CrpCfg		= 0xd0/4,
	Cts0		= 0xd4/4,
	Cts1		= 0xd8/4,
	Sched		= 0xe8/4,
		ModeHdmi	= 1<<0,
		HdmiActive	= 1<<1,

	/* dvp */
	MiscConfig	= 0x08/4,
		Hdmi0audoff	= 1<<3,

	/* dma40 channel */
	Cs		= 0x00/4,
		Active		= 1<<0,
		Int		= 1<<2,
		Prot		= 3<<8,
		Transactions	= 1<<25,
		Csgo		= 15<<20 | 10<<16 | Prot | Active,	/* panic qos, qos */
	Cb		= 0x04/4,
	Debug		= 0x0c/4,
		Dmareset	= 1<<23,
	Src		= 0x14/4,

	Aslot		= 4,		/* audio infoframe packet */
};

typedef struct Ctlr Ctlr;
typedef struct Dmacb Dmacb;

struct Dmacb
{
	u32int	ti;
	u32int	src;
	u32int	srci;
	u32int	dst;
	u32int	dsti;
	u32int	len;
	u32int	next;
	u32int	pad;
};

struct Ctlr
{
	QLock;
	Lock	lk;
	Rendez	r;
	u32int	*hd;
	u32int	*hdmi;
	u32int	*dma;
	Dmacb	*cb;
	u32int	*ring;
	uintptr	pa;
	int	active;
	int	ri;		/* start of the period being played */
	int	wi;
	uchar	part[4];
	int	npart;
};

/* consumer, 44100Hz, 16 bit */
static uchar cstatus[24] = { 0x04, 0x82, 0x00, 0x00, 0x02 };

static u32int
subframe(int s, int k, int ch)
{
	u32int w, p;

	w = ((u32int)s << 12) & 0x0ffff000;
	w |= (cstatus[k>>3] >> (k&7) & 1) << 30;
	p = w >> 4;
	p ^= p >> 16;
	p ^= p >> 8;
	p ^= p >> 4;
	p ^= p >> 2;
	p ^= p >> 1;
	w |= (p & 1) << 31;
	if(ch)
		w |= 0x4;
	else if(k == 0)
		w |= 0x8;
	else
		w |= 0x2;
	return w;
}

static void
putframe(Ctlr *ctlr, int l, int r)
{
	int i;

	i = ctlr->wi;
	ctlr->ring[2*i] = subframe(l, i % 192, 0);
	ctlr->ring[2*i+1] = subframe(r, i % 192, 1);
	ctlr->wi = (i + 1) % Nframe;
}

static int
pending(Ctlr *ctlr)
{
	return (ctlr->wi - ctlr->ri + Nframe) % Nframe;
}

static int
canwrite(void *arg)
{
	return pending(arg) < Nframe-1;
}

static void
streamstart(Ctlr *ctlr)
{
	coherence();
	ctlr->dma[Cb] = PADDR(&ctlr->cb[ctlr->ri / Perframes]) >> 5;
	ctlr->dma[Cs] = Csgo;
	ctlr->active = 1;
}

static void
streamstop(Ctlr *ctlr)
{
	int i;

	ctlr->dma[Cs] = Csgo & ~Active;
	for(i = 0; i < 1000 && (ctlr->dma[Cs] & Transactions) != 0; i++)
		microdelay(1);
	ctlr->dma[Cs] = Prot;
	ctlr->dma[Debug] |= Dmareset;
	ctlr->active = 0;
}

/* start once a whole period is there */
static void
kick(Ctlr *ctlr)
{
	ilock(&ctlr->lk);
	if(!ctlr->active && pending(ctlr) >= Perframes)
		streamstart(ctlr);
	iunlock(&ctlr->lk);
}

static void
hdmiinterrupt(Ureg*, void *arg)
{
	Ctlr *ctlr;
	u32int pos;

	ctlr = arg;
	ilock(&ctlr->lk);
	if((ctlr->dma[Cs] & Int) == 0){
		iunlock(&ctlr->lk);
		return;
	}
	ctlr->dma[Cs] = Csgo | Int;
	pos = (ctlr->dma[Src] - (u32int)ctlr->pa) / 8;
	ctlr->ri = pos / Perframes % Nper * Perframes;
	if(pending(ctlr) < Perframes)
		streamstop(ctlr);
	iunlock(&ctlr->lk);
	wakeup(&ctlr->r);
}

static long
hdmibuffered(Audio *adev)
{
	return pending(adev->ctlr) * 4;
}

static long
hdmiwrite(Audio *adev, void *vp, long n, vlong)
{
	Ctlr *ctlr;
	uchar *p, *e, *f;
	int nfree;

	ctlr = adev->ctlr;
	p = vp;
	e = p + n;
	qlock(ctlr);
	if(waserror()){
		qunlock(ctlr);
		nexterror();
	}
	while(p < e){
		nfree = Nframe-1 - pending(ctlr);
		if(nfree == 0){
			kick(ctlr);
			tsleep(&ctlr->r, canwrite, ctlr, 100);
			continue;
		}
		for(; nfree > 0 && p < e; nfree--){
			while(ctlr->npart < 4 && p < e)
				ctlr->part[ctlr->npart++] = *p++;
			if(ctlr->npart < 4)
				break;
			f = ctlr->part;
			putframe(ctlr, (short)(f[0] | f[1]<<8), (short)(f[2] | f[3]<<8));
			ctlr->npart = 0;
		}
		kick(ctlr);
	}
	poperror();
	qunlock(ctlr);
	return n;
}

static void
hdmiclose(Audio *adev, int mode)
{
	Ctlr *ctlr;

	if(mode == OREAD)
		return;
	ctlr = adev->ctlr;
	qlock(ctlr);
	ctlr->npart = 0;
	/* pad the last period, unless interrupted */
	while(ctlr->wi % Perframes){
		if(canwrite(ctlr)){
			putframe(ctlr, 0, 0);
			continue;
		}
		kick(ctlr);
		if(waserror())
			break;
		tsleep(&ctlr->r, canwrite, ctlr, 100);
		poperror();
	}
	kick(ctlr);
	qunlock(ctlr);
}

static int
packetwait(Ctlr *ctlr, int on)
{
	int i;

	for(i = 0; i < 100; i++){
		if(((ctlr->hdmi[RamPacketSts] >> Aslot) & 1) == on)
			return 0;
		delay(1);
	}
	return -1;
}

static int
infoframe(Ctlr *ctlr)
{
	u32int *slot;
	int i;

	ctlr->hdmi[RamPacketCfg] &= ~(1<<Aslot);
	if(packetwait(ctlr, 0) < 0)
		return -1;
	/* type 0x84, version 1, length 10, checksum, 2 channels */
	slot = (u32int*)(VIRTIO + 0x703800 + Aslot*0x24);
	slot[0] = 0x000a0184;
	slot[1] = 0x00000170;
	for(i = 2; i < 0x24/4; i++)
		slot[i] = 0;
	ctlr->hdmi[RamPacketCfg] |= 1<<Aslot;
	return packetwait(ctlr, 1);
}

static int
hdmireset(Audio *adev)
{
	static Ctlr ctlr[1];
	u32int *dvp;
	Dmacb *cb;
	uintptr pa;
	char *p;
	int i, dreq;

	if(ctlr->ring != nil)
		return -1;
	ctlr->hd = (u32int*)(VIRTIO + 0x720000);
	ctlr->hdmi = (u32int*)(VIRTIO + 0x701400);
	ctlr->dma = (u32int*)(VIRTIO1 + 0x10000 + 6*0x100);	/* channel 6 */
	dvp = (u32int*)(VIRTIO + 0x700000);

	if((ctlr->hdmi[Sched] & (ModeHdmi|HdmiActive)) != (ModeHdmi|HdmiActive))
		return -1;
	dvp[MiscConfig] &= ~Hdmi0audoff;

	ctlr->hd[MaiCtl] = Dlate | Flush | Errore | Errorf | Reset;
	ctlr->hd[MaiSmp] = 120000<<8 | (49-1);	/* 108MHz / 44100 */
	ctlr->hd[MaiCtl] = 2<<4 | Wholsmp | Chalign | Enable;
	ctlr->hd[MaiFmt] = 2<<16 | 8<<8;	/* pcm, 44100 */
	ctlr->hdmi[AudioPacket] = 1<<29 | 1<<24 | 8<<10 | 3;
	ctlr->hd[MaiThr] = 0x10<<23 | 0x10<<15 | 0x1c<<7 | 0x1c;
	ctlr->hdmi[MaiConfig] = 1<<27 | 1<<26 | 3;
	ctlr->hdmi[MaiChmap] = 1<<4;
	ctlr->hdmi[CrpCfg] = 1<<24 | 6272;	/* hardware cts */
	ctlr->hdmi[Cts0] = 165000;		/* 148.5MHz */
	ctlr->hdmi[Cts1] = 165000;
	if(infoframe(ctlr) < 0){
		print("hdmi: audio infoframe timeout\n");
		return -1;
	}

	dreq = 10;
	if((p = getconf("*pinctrl")) == nil || strstr(p, "2712d0") != nil)
		dreq = 12;	/* moved in the d0 stepping */

	ctlr->cb = ucalloc(Nper*sizeof(Dmacb));
	ctlr->ring = ucalloc(Nframe*8);
	ctlr->pa = PADDR(ctlr->ring);
	for(i = 0; i < Nper; i++){
		cb = &ctlr->cb[i];
		pa = ctlr->pa + i*Perframes*8;
		cb->ti = 1<<15 | dreq<<9 | 1<<2 | 1<<0;	/* dreq, wait for writes, interrupt */
		cb->src = pa;
		cb->srci = 1<<12 | 1<<14 | 3<<8 | pa>>32;
		cb->dst = 0x7c720000 + MaiData;
		cb->dsti = 3<<8 | 0x10;
		cb->len = Perframes*8;
		cb->next = PADDR(&ctlr->cb[(i+1) % Nper]) >> 5;
	}
	ctlr->dma[Cs] = Prot;
	ctlr->dma[Debug] |= Dmareset;
	intrenable(IRQdma6, hdmiinterrupt, ctlr, BUSUNKNOWN, "hdmiaudio");

	adev->ctlr = ctlr;
	adev->write = hdmiwrite;
	adev->close = hdmiclose;
	adev->buffered = hdmibuffered;
	return 0;
}

void
audiohdmilink(void)
{
	addaudiocard("hdmi", hdmireset);
}
