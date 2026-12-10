#include "../bcm64/fns.h"

extern void fbearly(void);
extern void* ucalloc(usize);
extern vlong psci(u32int, uvlong, uvlong, uvlong);
extern uintptr memholebase, memholelimit;
