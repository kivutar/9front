/*
 * bcm2712 clock: the generic virtual timer
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "ureg.h"
#include "../arm64/sysreg.h"

enum {
	Enable	= 1<<0,
	Imask	= 1<<1,
	Istatus = 1<<2,

	MinPeriod	= 10,
};

static uvlong freq;

void
clockshutdown(void)
{
	syswr(CNTV_CTL_EL0, Imask);
}

static void
localclockintr(Ureg *ureg, void *)
{
	timerintr(ureg, 0);
}

void
clockinit(void)
{
	syswr(PMCR_EL0, 1<<6 | 7);
	syswr(PMCNTENSET, 1<<31);
	syswr(PMUSERENR_EL0, 1<<2);
	syswr(CNTKCTL_EL1, 1<<1);

	syswr(CNTV_TVAL_EL0, ~0UL);
	syswr(CNTV_CTL_EL0, Enable);

	if(m->machno == 0)
		freq = sysrd(CNTFRQ_EL0);
	m->cyclefreq = freq;

	if(m->machno == 0)
		m->cpuhz = getclkrate(ClkArm);
	else
		m->cpuhz = MACHP(0)->cpuhz;
	m->cpumhz = (m->cpuhz + Mhz/2 - 1) / Mhz;

	intrenable(IRQcntvns, localclockintr, nil, BUSUNKNOWN, "clock");
}

void
timerset(uvlong next)
{
	vlong period;

	period = next - fastticks(nil);
	if(period < MinPeriod)
		period = MinPeriod;
	else if(period > 0x7FFFFFFF)
		period = 0x7FFFFFFF;
	syswr(CNTV_TVAL_EL0, period);
}

uvlong
fastticks(uvlong *hz)
{
	if(hz)
		*hz = freq;
	return sysrd(CNTVCT_EL0);
}

ulong
perfticks(void)
{
	return fastticks(nil);
}

ulong
µs(void)
{
	return fastticks2us(fastticks(nil));
}

void
microdelay(int n)
{
	ulong now;

	now = µs();
	while(µs() - now < n);
}

void
delay(int n)
{
	while(--n >= 0)
		microdelay(1000);
}

void
synccycles(void)
{
	static Ref r1, r2;
	int s;

	s = splhi();
	r2.ref = 0;
	incref(&r1);
	while(r1.ref != conf.nmach)
		;
	incref(&r2);
	while(r2.ref != conf.nmach)
		;
	r1.ref = 0;
	splx(s);
}

void
armtimerset(int)
{
}
