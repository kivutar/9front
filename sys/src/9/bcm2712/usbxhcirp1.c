#include	"u.h"
#include	"../port/lib.h"
#include	"mem.h"
#include	"dat.h"
#include	"fns.h"
#include	"io.h"
#include	"../port/error.h"
#include	"../port/usb.h"
#include	"../port/usbxhci.h"
#include	"rp1.h"

static u64int
rp1dmaaddr(void *va)
{
	return Rp1Dma + PADDR(va);
}

static int
reset(Hci *hp)
{
	static Xhci *ctlrs[2];
	static int irqs[2] = { 31, 36 };
	u32int *rp1;
	uintptr pa;
	Xhci *ctlr;
	int i;

	if((rp1 = rp1regs()) == nil)
		return -1;
	for(i=0; i<nelem(ctlrs); i++){
		if(ctlrs[i] == nil){
			pa = Rp1Usb0 + i*Rp1UsbSize;
			ctlr = xhcialloc(rp1 + pa/4, pa, Rp1UsbSize);
			if(ctlr == nil)
				break;
			ctlrs[i] = ctlr;
			goto Found;
		}
	}
	return -1;

Found:
	ctlr->dmaaddr = rp1dmaaddr;
	hp->tbdf = BUSUNKNOWN;
	hp->irq = rp1irq(irqs[i], 0);
	xhcilinkage(hp, ctlr);
	return 0;
}

void
usbxhcirp1link(void)
{
	addhcitype("xhci", reset);
}
