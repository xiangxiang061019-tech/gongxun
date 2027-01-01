#include <string.h>
#include "fixtures/01OPS-V3.1/protocol.h"

int board_decode(const uint8_t *data,int n,void *copy){
    ops_parser_t parser={0};
    ops_request_t request={0};
    for(int i=0;i<n;i++)if(Ops_feed(&parser,data[i],&request)){
        memcpy(copy,&request.data,sizeof(request.data));
        return request.seq;
    }
    return -1;
}
