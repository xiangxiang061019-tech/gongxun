/* Private wrist veto only. Baseline MJPEG, exact integer IDCT, same
 * smooth BGR upsampling as the normal frame. No partial frame goes to
 * a shared slot. A malformed JPEG returns a failed observation, never a
 * partially decoded target. Keep libjpeg's non-local error exit in C. */
#include <stdio.h>
#include <stdlib.h>
#include <setjmp.h>
#include <stdint.h>
#include <jpeglib.h>
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif
struct scratch {
    struct jpeg_error_mgr err;
    jmp_buf escape;
    struct jpeg_decompress_struct info;
};
static void failure(j_common_ptr c) {
    struct scratch *s=(struct scratch *)c->err;
    longjmp(s->escape,1);
}
static void warning(j_common_ptr c,int level) {
    if (level<0) failure(c);
}
static int extract(j_decompress_ptr c, const uint8_t *input,unsigned long n,
                   uint8_t *out, unsigned x,unsigned y,unsigned width,unsigned height) {
    jpeg_mem_src(c,input,n);
    if (jpeg_read_header(c,TRUE)!=JPEG_HEADER_OK ||
        !((c->image_width==1280 && c->image_height==720) ||
          (c->image_width==1920 && c->image_height==1080)) ||
        c->data_precision!=8 ||
        x>=c->image_width || y>=c->image_height ||
        width>c->image_width-x || height>c->image_height-y ||
        c->progressive_mode || c->arith_code || c->num_components!=3 ||
        c->jpeg_color_space!=JCS_YCbCr || jpeg_has_multiple_scans(c)) return 0;
    c->out_color_space=JCS_EXT_BGR;
    c->do_fancy_upsampling=TRUE;
    c->dct_method=JDCT_ISLOW;
    if (!jpeg_start_decompress(c) || c->output_components!=3) return 0;
    JDIMENSION left=x,w=width;
    jpeg_crop_scanline(c,&left,&w);
    if (left!=x || w!=width || c->output_width!=width ||
        jpeg_skip_scanlines(c,y)!=y) return 0;
    JSAMPROW line[16];
    while (c->output_scanline<y+height) {
        unsigned start=c->output_scanline,count=y+height-start;
        if (count>16) count=16;
        for (unsigned i=0;i<count;i++) line[i]=out+3*(start+i-y)*width;
        if (jpeg_read_scanlines(c,line,count)==0)return 0;
    }
    return 1;
}
static int has_end(const uint8_t *input,unsigned long length) {
    while(length>2 && !input[length-1])--length;
    return length>=100 && input[length-2]==255 && input[length-1]==217;
}
API int r1_read_window(const uint8_t *input,unsigned long n,uint8_t *out,size_t capacity,
                    unsigned x,unsigned y,unsigned width,unsigned height) {
    if(!input||!out||n<100||n>8*1024*1024||input[0]!=255||input[1]!=216||
        x>=1920||y>=1080||width<32||height<32||width>1920-x||height>1080-y||
        capacity<(size_t)width*height*3U)return 0;
    /* A crop stops before the final scanline. Reject truncated USB frames
     * explicitly, tolerating trailing zero padding from the UVC driver. */
    if (!has_end(input,n)) return 0;
    struct scratch *s=calloc(1,sizeof(*s));
    if(!s)return 0;
    s->info.err=jpeg_std_error(&s->err);
    s->err.error_exit=failure;
    s->err.emit_message=warning;
    if(setjmp(s->escape)) {
        jpeg_destroy_decompress(&s->info);
        free(s);
        return 0;
    }
    jpeg_create_decompress(&s->info);
    int ok=extract(&s->info,input,n,out,x,y,width,height);
    jpeg_destroy_decompress(&s->info);
    free(s);
    return ok;
}
