/* Keep the OPS decoder separate from the F429 namespace. */
#include "protocol.h"
#include <string.h>
int peer_cmd(const uint8_t *p,unsigned n,void *data)
{
    ops_parser_t s={0};
    ops_request_t q={0};
    for(unsigned i=0;i<n;i++) if(Ops_feed(&s,p[i],&q)) {
        memcpy(data,&q.data,sizeof(q.data));
        return q.seq;
    }
    return -1;
}
