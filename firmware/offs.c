#include <stdio.h>
#include <stddef.h>
#include "stub.h"
#define O(f) printf("\"%s\": %zu, ", #f, offsetof(cb_t, f))
int main(void)
{
    printf("{");
    O(cmd); O(next); O(orig); O(runs); O(ring); O(mask); O(idx); O(left); O(chunk); O(trig); O(cyc); O(arg); O(res);
    O(zb.P); O(zb.max_err); O(zb.out); O(zb.out_cap); O(zb.gate); O(zb.gmax); O(zb.kthr); O(zb.use); O(zb.qmin); O(zb.qmax); O(zb.qerr); O(zb.tmo); O(zb.sp_rot); O(zb.wthr);
    O(zb.out_len); O(zb.nframes); O(zb.nsync); O(zb.nsamp); O(zb.nproc); O(zb.nburst); O(zb.ntmo); O(zb.floor);
    O(zb.nquick); O(zb.state); O(zb.nstep); O(zb.nabort); O(zb.nwdet); O(zb.nsym); O(zb.total_sym);
    printf("\"zb.fd_pos\": %zu, \"zb.fd_end\": %zu, ", offsetof(cb_t, zb.cand_left), offsetof(cb_t, zb.hit_first));
    printf("\"size\": %zu}\n", sizeof(cb_t));
    return 0;
}
