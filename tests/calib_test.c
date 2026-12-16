#include "axis_encoder_calib.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
int main(void){
    unsigned cases=0;
    for(int p=3;p<=32;p++)for(int dir=-1;dir<=1;dir+=2)for(int i=0;i<3;i++){
        int zero=(int[]){0,65500,8781}[i];
        float s=(float[]){0,-78,48}[i],c=(float[]){0,12,-23}[i];
        axis_encoder_calib_cfg.pole_pairs=p;
        axis_encoder_calib_cfg.scan_rad_s=p*(i==0?.75f:1.6f+i*.4f);
        axis_encoder_calib_cfg.align_current_a=3+i*8;
        axis_encoder_calib_init();
        axis_encoder_calib_cmd.run=true;
        axis_encoder_calib_output_t *o=&axis_encoder_calib_output;
        int prev=0,theta=0;
        float last_id=0;
        for(unsigned k=0;k<axis_encoder_calib_timeout_ms()*20u;k++){
            theta+=(int16_t)(o->theta_e-prev);
            prev=o->theta_e;
            double x=zero+theta/(double)p, a=x*6.283185307179586/65536;
            axis_encoder_calib_fb.pri_raw=(uint16_t)(dir*lround(x+s*sin(2*a)+c*cos(2*a)
                +12*sin(4*a)+5*cos(16*a)+3*sin(24*a)));
            axis_encoder_calib_fb.pri_valid=true;
            axis_encoder_calib_loop();
            if(k<16000) {
                assert(o->id>=last_id && o->id<=axis_encoder_calib_cfg.align_current_a);
                last_id=o->id;
            }
            if(o->state!=AXIS_ENCODER_CALIB_RUNNING)break;
        }
        assert(o->state==AXIS_ENCODER_CALIB_DONE && o->result.pri_reverse==(dir<0));
        assert(fabs((double)(int16_t)(o->result.electrical_zero-zero))<=2);
        assert(fabs(o->result.sin2_counts-s)<2 && fabs(o->result.cos2_counts-c)<2);
        const axis_encoder_table_t *t=&o->result.table;
        assert(t->length==64 && axis_encoder_table_valid(t,p));
        for (unsigned j=0;j<64;j++) {
            double a=(t->origin+1024*j)*6.283185307179586/65536;
            double expected=s*sin(2*a)+c*cos(2*a)+12*sin(4*a)+5*cos(16*a);
            assert(fabs(t->error_q6[j]/64.0-expected)<2);
        }
        cases++;
    }
    axis_encoder_table_t t={.length=64,.origin=65024};
    t.error_q6[63]=-64*10;
    t.error_q6[0]=64*10;
    assert(axis_encoder_table_correct(&t,64512)==64512);
    assert(axis_encoder_table_correct(&t,0)==65531);
    t.error_q6[0]=32767;
    assert(!axis_encoder_table_valid(&t,16));
    printf("PASS %u cases including scans longer than 10 s, 64-point LUT and wrap\n",cases);
}
