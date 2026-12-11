#include "../bcm64/io.h"

enum {
	IRQuart10	= 56,
	IRQdma6		= 22,		/* gic spi 86 */
	IRQcntvns	= IRQlocal + 3,
	IRQmip0		= 32+128,	/* gic intid of rp1 msi-x vector 0 */
};
