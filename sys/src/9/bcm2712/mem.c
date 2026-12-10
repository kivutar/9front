#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

#define INITMAP	(ROUND((uintptr)end + BY2PG, PGLSZ(1))-KZERO)

/*
 * Create initial identity map in top-level page table
 * (L1BOT) for TTBR0. This page table is only used until
 * mmu1init() loads m->mmutop.
 */
void
mmuidmap(uintptr *l1bot)
{
	uintptr pa, attr, *l0;

	attr = PTEWRITE | PTEAF | PTEKERNEL | PTEUXN | PTESH(SHARE_INNER);
	l0 = (uintptr*)(L0LOW-KZERO);
	for(pa = PHYSDRAM; pa < 2*PGLSZ(1); pa += BY2PG){
		if(pa < LOWRAMBASE || pa >= LOWRAMTOP)
			*l0++ = 0;
		else
			*l0++ = pa | PTEVALID | PTEPAGE | attr;
	}
	for(pa = PHYSDRAM; pa < 2*PGLSZ(1); pa += PGLSZ(1))
		l1bot[PTLX(pa, PTLEVELS-1)] = (L0LOW-KZERO + pa/PGLSZ(1)*BY2PG) | PTEVALID | PTETABLE;
}

static void
mapio(uintptr *l1, uintptr pa, uintptr va, uintptr size)
{
	uintptr pe, attr;

	attr = PTEWRITE | PTEAF | PTEKERNEL | PTEUXN | PTEPXN | PTESH(SHARE_OUTER) | PTEDEVICE;
	pe = pa + size;
	for(; pa < pe; pa += PGLSZ(1), va += PGLSZ(1)){
		if(((pa|va) & PGLSZ(1)-1) != 0){
			l1[PTL1X(va, 1)] = (uintptr)l1 | PTEVALID | PTETABLE;
			for(; pa < pe && ((va|pa) & PGLSZ(1)-1) != 0; pa += PGLSZ(0), va += PGLSZ(0)){
				assert(l1[PTLX(va, 0)] == 0);
				l1[PTLX(va, 0)] = pa | PTEVALID | PTEPAGE | attr;
			}
			break;
		}
		l1[PTL1X(va, 1)] = pa | PTEVALID | PTEBLOCK | attr;
	}
}

/*
 * Create initial shared kernel page table (L1) for TTBR1.
 * This page table coveres KZERO, VIRTIO and VIRTIO1.
 */
void
mmu0init(uintptr *l1)
{
	uintptr va, pa, pe;

	/* KZERO */
	pe = -KZERO;
	for(pa = PHYSDRAM, va = KZERO; pa < pe; pa += PGLSZ(1), va += PGLSZ(1))
		l1[PTL1X(va, 1)] = (L0LOW-KZERO + pa/PGLSZ(1)*BY2PG) | PTEVALID | PTETABLE;

	/* VIRTIO */
	mapio(l1, 0x107C000000ULL, VIRTIO, 0x04000000);

	/* VIRTIO1: sdhc, pcie, mip */
	mapio(l1, 0x1000000000ULL, VIRTIO1, 0x1000000);

	if(PTLEVELS > 2)
	for(va = KSEG0; va != 0; va += PGLSZ(2))
		l1[PTL1X(va, 2)] = (uintptr)&l1[L1TABLEX(va, 1)] | PTEVALID | PTETABLE;
	if(PTLEVELS > 3)
	for(va = KSEG0; va != 0; va += PGLSZ(3))
		l1[PTL1X(va, 3)] = (uintptr)&l1[L1TABLEX(va, 2)] | PTEVALID | PTETABLE;
}

/* the firmware framebuffer, see fbearly */
uintptr memholebase, memholelimit;

/* uncached memory for ucalloc() at the top of the first bank */
enum { Ucramsize = 1*MiB };
static uintptr ucrambase, ucramtop;

static void
memhole(void)
{
	Confmem *cm;

	for(cm = conf.mem; cm < &conf.mem[nelem(conf.mem)]; cm++){
		if(cm->limit <= memholebase || cm->base >= memholelimit)
			continue;
		if(cm->base < memholebase)
			cm->limit = memholebase;
		else
			cm->base = memholelimit;
	}
}

void
meminit(void)
{
	uvlong memsize = 0;
	uintptr pa, va;
	char *p, *e;
	int i;

	if(p = getconf("*maxmem")){
		memsize = strtoull(p, &e, 0) - PHYSDRAM;
		for(i = 1; i < nelem(conf.mem); i++){
			if(e <= p || *e != ' ')
				break;
			p = ++e;
			conf.mem[i].base = strtoull(p, &e, 0);
			if(e <= p || *e != ' ')
				break;
			p = ++e;
			conf.mem[i].limit = strtoull(p, &e, 0);
		}
	}

	if (memsize < INITMAP)		/* sanity */
		memsize = INITMAP;

	conf.mem[0].base = PHYSDRAM;
	conf.mem[0].limit = PHYSDRAM + memsize;
	memhole();
	conf.mem[0].limit -= Ucramsize;
	ucrambase = ucramtop = conf.mem[0].limit;

	/*
	 * now we know the real memory regions, unmap
	 * everything above INITMAP and map again with
	 * the proper sizes.
	 */
	coherence();
	for(va = INITMAP+KZERO; va != 0; va += PGLSZ(1))
		((uintptr*)L1)[PTL1X(va, 1)] = 0;
	flushtlb();

	pa = PGROUND((uintptr)end)-KZERO;
	for(i=0; i<nelem(conf.mem); i++){
		if(conf.mem[i].limit >= KMAPEND-KMAP)
			conf.mem[i].limit = KMAPEND-KMAP;

		if(conf.mem[i].limit <= conf.mem[i].base){
			conf.mem[i].limit = conf.mem[i].base = 0;
			continue;
		}

		/* take kernel out of allocatable space */
		if(pa > conf.mem[i].base && pa < conf.mem[i].limit)
			conf.mem[i].base = pa;

		kmapram(conf.mem[i].base, conf.mem[i].limit);
	}
	flushtlb();
	mmukmap((KZERO+ucrambase) | PTEUNCACHED, ucrambase, Ucramsize);

	/* rampage() is now done, count up the pages for each bank */
	for(i=0; i<nelem(conf.mem); i++)
		conf.mem[i].npage = (conf.mem[i].limit - conf.mem[i].base)/BY2PG;
}

void*
ucalloc(usize size)
{
	static Lock lk;
	uintptr pa;

	lock(&lk);
	pa = ucramtop;
	ucramtop = ROUND(pa+size, 64);
	if(ucramtop > ucrambase+Ucramsize)
		panic("ucalloc: need %zd bytes", size);
	unlock(&lk);
	return (void*)(KZERO+pa);
}
