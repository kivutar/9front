enum {
	Rp1Size		= 0x410000,
	Rp1Usb0		= 0x200000,
	Rp1UsbSize	= 0x100000,
};
#define Rp1Dma	0x1000000000ULL

u32int*	rp1regs(void);
int	rp1irq(int, int);
void	rp1iack(int);
