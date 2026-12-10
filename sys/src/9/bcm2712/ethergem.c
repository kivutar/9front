/*
 * RP1 ethernet: cadence gem, 64-bit descriptors,
 * broadcom BCM54213PE phy (rgmii).
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/error.h"
#include "../port/netif.h"
#include "../port/etherif.h"
#include "../port/ethermii.h"
#include "rp1.h"

enum {
	Rbsz		= 2048,
	Maxtu		= 1536,
	Nrd		= 256,
	Ntd		= 256,

	Ncr		= 0x000/4,
		Re		= 1<<2,
		Te		= 1<<3,
		Mpe		= 1<<4,
		Clrstat		= 1<<5,
		Tstart		= 1<<9,
	Ncfgr		= 0x004/4,
		Spd		= 1<<0,
		Fd		= 1<<1,
		Caf		= 1<<4,
		Mti		= 1<<6,
		Big		= 1<<8,
		Gbe		= 1<<10,
		Rmfcs		= 1<<17,
		Mdcshift	= 18,
		Dbwshift	= 21,
	Nsr		= 0x008/4,
		Idle		= 1<<2,
	Usrio		= 0x00c/4,
		Rgmii		= 1<<0,
	Dmacfg		= 0x010/4,
		Addr64		= 1<<30,
	Tsr		= 0x014/4,
	Rbqp		= 0x018/4,
	Tbqp		= 0x01c/4,
	Rsr		= 0x020/4,
	Isr		= 0x024/4,
	Ier		= 0x028/4,
	Idr		= 0x02c/4,
		Rcomp		= 1<<1,
		Rxubr		= 1<<2,
		Tcomp		= 1<<7,
	Man		= 0x034/4,
	Hrb		= 0x080/4,
	Hrt		= 0x084/4,
	Sa1b		= 0x088/4,
	Sa1t		= 0x08c/4,
	Dcfg1		= 0x280/4,
	Tbqph		= 0x4c8/4,
	Rbqph		= 0x4d4/4,

	/* descriptor word 0 (rx) */
	Rxused		= 1<<0,
	Rxwrap		= 1<<1,
	/* descriptor word 1 */
	Rxsof		= 1<<14,
	Rxeof		= 1<<15,
	Txlast		= 1<<15,
	Txwrap		= 1<<30,
	Txused		= 1<<31,

	Ethirq		= 6,		/* rp1 */
};

typedef struct Desc Desc;
typedef struct Ctlr Ctlr;

struct Desc
{
	u32int	addr;
	u32int	ctl;
	u32int	addrh;
	u32int	pad;
};

struct Ctlr
{
	Lock;
	u32int	*regs;

	Bpool	pool[1];

	Desc	*rd;
	Desc	*td;
	Block	*rb[Nrd];
	Block	*tb[Ntd];
	int	rdi;
	int	tdh;		/* next to fill */
	int	tdt;		/* next to free */

	Rendez	rx[1];
	Rendez	tx[1];
	Rendez	free[1];
	Rendez	link[1];
	Mii	mii[1];

	QLock;
	char	attached;
};

static void
interrupt(Ureg*, void *arg)
{
	Ether *edev = arg;
	Ctlr *ctlr = edev->ctlr;
	u32int sts;

	sts = ctlr->regs[Isr];
	ctlr->regs[Isr] = sts;
	if(sts & (Rcomp|Rxubr))
		wakeup(ctlr->rx);
	if(sts & Tcomp)
		wakeup(ctlr->free);
	rp1iack(Ethirq);
}

static void
setdma(Desc *d, void *v, u32int flags)
{
	u64int pa;

	pa = Rp1Dma + PADDR(v);
	d->addrh = pa>>32;
	d->addr = (u32int)pa | flags;
}

static void
replenish(Ctlr *ctlr, int i)
{
	Desc *d;
	Block *b;

	while((b = iallocbp(ctlr->pool)) == nil)
		resrcwait("out of gem rx buffers");
	dmaflush(1, b->rp, Rbsz);
	ctlr->rb[i] = b;
	d = &ctlr->rd[i];
	d->ctl = 0;
	setdma(d, b->rp, Rxused | (i == Nrd-1 ? Rxwrap : 0));
	coherence();
	d->addr &= ~Rxused;
}

static int
rxready(void *arg)
{
	Ctlr *ctlr = arg;

	return ctlr->rd[ctlr->rdi].addr & Rxused;
}

static void
recvproc(void *arg)
{
	Ether *edev = arg;
	Ctlr *ctlr = edev->ctlr;
	Block *b;
	u32int s;
	int i;

	while(waserror())
		;

	for(;;){
		if(!rxready(ctlr)){
			tsleep(ctlr->rx, rxready, ctlr, 100);
			continue;
		}
		coherence();
		i = ctlr->rdi;
		s = ctlr->rd[i].ctl;
		b = ctlr->rb[i];
		replenish(ctlr, i);
		ctlr->rdi = (i+1) % Nrd;
		if((s & (Rxsof|Rxeof)) != (Rxsof|Rxeof)){
			freeb(b);
			continue;
		}
		dmaflush(0, b->rp, Rbsz);
		b->wp += s & 0x1fff;
		etheriq(edev, b);
	}
}

static int
txavail(void *arg)
{
	Ctlr *ctlr = arg;

	return (ctlr->tdh+1) % Ntd != ctlr->tdt;
}

static void
sendproc(void *arg)
{
	Ether *edev = arg;
	Ctlr *ctlr = edev->ctlr;
	Desc *d;
	Block *b;
	int i;

	while(waserror())
		;

	for(;;){
		if(!txavail(ctlr)){
			sleep(ctlr->tx, txavail, ctlr);
			continue;
		}
		if((b = qbread(edev->oq, 100000)) == nil)
			break;
		i = ctlr->tdh;
		ctlr->tb[i] = b;
		dmaflush(1, b->rp, BLEN(b));
		d = &ctlr->td[i];
		setdma(d, b->rp, 0);
		coherence();
		d->ctl = BLEN(b) | Txlast | (i == Ntd-1 ? Txwrap : 0);
		ctlr->tdh = (i+1) % Ntd;
		ilock(ctlr);
		ctlr->regs[Ncr] |= Tstart;
		iunlock(ctlr);
	}
}

static int
txdone(void *arg)
{
	Ctlr *ctlr = arg;

	if(ctlr->tdt == ctlr->tdh)
		return 0;
	return ctlr->td[ctlr->tdt].ctl & Txused;
}

static void
freeproc(void *arg)
{
	Ether *edev = arg;
	Ctlr *ctlr = edev->ctlr;
	int i;

	while(waserror())
		;

	for(;;){
		if(!txdone(ctlr)){
			wakeup(ctlr->tx);
			tsleep(ctlr->free, txdone, ctlr, 100);
			continue;
		}
		i = ctlr->tdt;
		freeb(ctlr->tb[i]);
		ctlr->tb[i] = nil;
		ctlr->tdt = (i+1) % Ntd;
	}
}

static void
allocbufs(Ctlr *ctlr)
{
	Desc *d;
	int i;

	if(ctlr->pool->size == 0){
		ctlr->pool->size = Rbsz;
		growbp(ctlr->pool, Nrd*4);
	}
	if(ctlr->rd == nil){
		ctlr->rd = ucalloc(Nrd*sizeof(Desc));
		ctlr->td = ucalloc(Ntd*sizeof(Desc));
	}
	for(i = 0; i < Nrd; i++){
		d = &ctlr->rd[i];
		d->addr = Rxused | (i == Nrd-1 ? Rxwrap : 0);
		replenish(ctlr, i);
	}
	for(i = 0; i < Ntd; i++){
		d = &ctlr->td[i];
		d->addr = 0;
		d->addrh = 0;
		d->ctl = Txused | (i == Ntd-1 ? Txwrap : 0);
	}
	ctlr->rdi = 0;
	ctlr->tdh = ctlr->tdt = 0;
}

static void
freebufs(Ctlr *ctlr)
{
	int i;

	for(i = 0; i < Nrd; i++){
		if(ctlr->rb[i] != nil){
			freeb(ctlr->rb[i]);
			ctlr->rb[i] = nil;
		}
	}
}

static int
mdiowait(Ctlr *ctlr)
{
	int i;

	for(i = 0; (ctlr->regs[Nsr] & Idle) == 0; i++){
		if(i > 1000)
			return -1;
		microdelay(10);
	}
	return 0;
}

static int
mdiow(Mii *mii, int phy, int addr, int data)
{
	Ctlr *ctlr = mii->ctlr;

	ctlr->regs[Man] = 1<<30 | 1<<28 | phy<<23 | (addr&0x1f)<<18 | 2<<16 | (data & 0xffff);
	return mdiowait(ctlr);
}

static int
mdior(Mii *mii, int phy, int addr)
{
	Ctlr *ctlr = mii->ctlr;

	ctlr->regs[Man] = 1<<30 | 2<<28 | phy<<23 | (addr&0x1f)<<18 | 2<<16;
	if(mdiowait(ctlr) < 0)
		return -1;
	return ctlr->regs[Man] & 0xffff;
}

static int
bcmshdr(MiiPhy *phy, int reg)
{
	miimiw(phy, 0x1C, (reg & 0x1F) << 10);
	return miimir(phy, 0x1C) & 0x3FF;
}

static int
bcmshdw(MiiPhy *phy, int reg, int dat)
{
	return miimiw(phy, 0x1C, 0x8000 | (reg & 0x1F) << 10 | (dat & 0x3FF));
}

static void
linkproc(void *arg)
{
	Ether *edev = arg;
	Ctlr *ctlr = edev->ctlr;
	MiiPhy *phy;
	u32int cfg;
	int link = -1;

	while(waserror())
		;

	for(;;){
		tsleep(ctlr->link, return0, nil, 1000);
		phy = ctlr->mii->curphy;
		if(phy == nil)
			continue;
		miistatus(phy);
		if(phy->link == link)
			continue;
		link = phy->link;
		if(link){
			ilock(ctlr);
			cfg = ctlr->regs[Ncfgr] & ~(Spd|Fd|Gbe);
			switch(phy->speed){
			case 1000:	cfg |= Gbe; break;
			case 100:	cfg |= Spd; break;
			}
			if(phy->fd)
				cfg |= Fd;
			ctlr->regs[Ncfgr] = cfg;
			iunlock(ctlr);
			ethersetspeed(edev, phy->speed);
		}
		ethersetlink(edev, link);
	}
}

/*
 * phy reset is rp1 gpio 32, active low: drive it from
 * software (sys_rio1), pulse it for 5ms.
 */
static void
phyreset(u32int *rp1)
{
	u32int *ctrl, *pad, *rio;

	ctrl = rp1 + (0xd4000 + 4*8 + 4)/4;
	pad = rp1 + (0xf4000 + 4 + 4*4)/4;
	rio = rp1 + 0xe4000/4;
	*ctrl = (*ctrl & ~0x1f) | 5;
	*pad = (*pad & ~(1<<7)) | 1<<6;
	rio[0x3000/4] = 1<<4;
	rio[0x2000/4 + 1] = 1<<4;
	delay(5);
	rio[0x2000/4] = 1<<4;
	delay(30);
}

static void
shutdown(Ether *edev)
{
	Ctlr *ctlr = edev->ctlr;

	ctlr->regs[Idr] = ~0;
	ctlr->regs[Ncr] &= ~(Re|Te);
}

static void
attach(Ether *edev)
{
	Ctlr *ctlr = edev->ctlr;
	MiiPhy *phy;

	eqlock(ctlr);
	if(ctlr->attached){
		qunlock(ctlr);
		return;
	}
	if(waserror()){
		print("#l%d: %s\n", edev->ctlrno, up->errstr);
		delmiibus(ctlr->mii);
		shutdown(edev);
		freebufs(ctlr);
		qunlock(ctlr);
		nexterror();
	}

	allocbufs(ctlr);
	ctlr->regs[Rbqph] = (Rp1Dma + PADDR(ctlr->rd))>>32;
	ctlr->regs[Rbqp] = Rp1Dma + PADDR(ctlr->rd);
	ctlr->regs[Tbqph] = (Rp1Dma + PADDR(ctlr->td))>>32;
	ctlr->regs[Tbqp] = Rp1Dma + PADDR(ctlr->td);
	ctlr->regs[Ier] = Rcomp | Rxubr | Tcomp;
	ctlr->regs[Ncr] |= Re | Te;

	ctlr->mii->name = edev->name;
	ctlr->mii->ctlr = ctlr;
	ctlr->mii->mir = mdior;
	ctlr->mii->miw = mdiow;
	addmiibus(ctlr->mii);

	mii(ctlr->mii, ~0);
	phy = ctlr->mii->curphy;
	if(phy == nil)
		error("no phy");
	print("#l%d: phy%d id %.8ux oui %x\n",
		edev->ctlrno, phy->phyno, phy->id, phy->oui);

	miireset(phy);
	switch(phy->id){
	case 0x600d84a2:	/* BCM54213PE */
		/* mask interrupts */
		miimiw(phy, 0x10, miimir(phy, 0x10) | 0x1000);
		/* SCR3: clear DLLAPD_DIS */
		bcmshdw(phy, 0x05, bcmshdr(phy, 0x05) &~0x0002);
		/* APD: set APD_EN */
		bcmshdw(phy, 0x0a, bcmshdr(phy, 0x0a) | 0x0020);
		/* blinkenlights */
		bcmshdw(phy, 0x09, bcmshdr(phy, 0x09) | 0x0010);
		bcmshdw(phy, 0x0d, 3<<0 | 0<<4);
		break;
	}
	/* don't advertise EEE */
	miimmdw(phy, 7, 60, 0);
	miiane(phy, ~0, AnaAP|AnaP, ~0);

	ctlr->attached = 1;

	kproc("gem-recv", recvproc, edev);
	kproc("gem-send", sendproc, edev);
	kproc("gem-free", freeproc, edev);
	kproc("gem-link", linkproc, edev);

	qunlock(ctlr);
	poperror();
}

static void
prom(void *arg, int on)
{
	Ether *edev = arg;
	Ctlr *ctlr = edev->ctlr;

	ilock(ctlr);
	if(on)
		ctlr->regs[Ncfgr] |= Caf;
	else
		ctlr->regs[Ncfgr] &= ~Caf;
	iunlock(ctlr);
}

static void
multi(void *arg, uchar *ea, int on)
{
	Ether *edev = arg;
	Ctlr *ctlr = edev->ctlr;
	u64int a;
	int x;

	if(!on)
		return;
	a = (u64int)ea[0]     | (u64int)ea[1]<<8  | (u64int)ea[2]<<16 |
	    (u64int)ea[3]<<24 | (u64int)ea[4]<<32 | (u64int)ea[5]<<40;
	x = (a ^ a>>6 ^ a>>12 ^ a>>18 ^ a>>24 ^ a>>30 ^ a>>36 ^ a>>42) & 63;
	ilock(ctlr);
	if(x < 32)
		ctlr->regs[Hrb] |= 1<<x;
	else
		ctlr->regs[Hrt] |= 1<<(x-32);
	ctlr->regs[Ncfgr] |= Mti;
	iunlock(ctlr);
}

static int
pnp(Ether *edev)
{
	static Ctlr ctlr[1];
	u32int *rp1, dbw;

	if(ctlr->regs != nil)
		return -1;
	if((rp1 = rp1regs()) == nil)
		return -1;
	ctlr->regs = rp1 + 0x100000/4;

	edev->port = 0x100000;
	edev->irq = rp1irq(Ethirq, 1);
	edev->ctlr = ctlr;
	edev->attach = attach;
	edev->shutdown = shutdown;
	edev->promiscuous = prom;
	edev->multicast = multi;
	edev->arg = edev;
	edev->mbps = 1000;
	edev->maxmtu = Maxtu;

	parseether(edev->ea, getethermac());

	shutdown(edev);
	ctlr->regs[Tsr] = ~0;
	ctlr->regs[Rsr] = ~0;
	ctlr->regs[Isr] = ~0;
	ctlr->regs[Hrb] = 0;
	ctlr->regs[Hrt] = 0;
	ctlr->regs[Sa1b] = edev->ea[3]<<24 | edev->ea[2]<<16 | edev->ea[1]<<8 | edev->ea[0];
	ctlr->regs[Sa1t] = edev->ea[5]<<8 | edev->ea[4];
	switch(ctlr->regs[Dcfg1]>>25 & 7){
	case 4:	dbw = 2; break;
	case 2:	dbw = 1; break;
	default:	dbw = 0; break;
	}
	ctlr->regs[Ncfgr] = 6<<Mdcshift | dbw<<Dbwshift | Rmfcs | Big | Gbe | Fd;
	ctlr->regs[Usrio] = Rgmii;
	ctlr->regs[Dmacfg] = Addr64 | (Rbsz/64)<<16 | 1<<10 | 3<<8 | 16;
	ctlr->regs[Ncr] = Mpe | Clrstat;
	phyreset(rp1);

	intrenable(edev->irq, interrupt, edev, BUSUNKNOWN, edev->name);
	return 0;
}

void
ethergemlink(void)
{
	addethercard("gem", pnp);
}
