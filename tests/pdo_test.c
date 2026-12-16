// 复用三相电机模型，模拟器与实机链接相同的 PDO 和 Axis 代码。
#define main axis_regression
#include "axis_test.c"
#undef main
#include "host_pdo.h"
#include "od.h"
#include "sys_control.h"

static inline uint16_t test_word(void)
{
    uint8_t data[4];
    CHECK(OD_read(OD_STATUS, data)==CS_R_ACK_2);
    return data[0] | ((uint16_t)data[1]<<8);
}
#include "sys_params.h"
#include "sys_update.h"
#include "update_sdo.h"
#include <string.h>

volatile sys_params_status_t sys_params_status;
static bool busy;
bool sys_params_poll(bool fresh)
{
    if (sys_update_queued()) sys_update_work(fresh && !enabled && !busy);
    return busy || sys_update_state() != UPDATE_IDLE;
}
bool sys_params_request_all(void)
{
    if (busy || enabled) return false;
    sys_params_status.saved = (1u << PARAM_COUNT) - 1u;
    return true;
}
bool sys_params_busy(void) { return busy || sys_update_state() != UPDATE_IDLE; }
bool sys_params_idle_confirmed(void)
{
    return axis_idle(&axis_fb) && !enabled && axis_cmd.request == AXIS_REQUEST_NONE;
}
bool sys_params_request_save(size_t index)
{
    if (busy || enabled || index>=PARAM_COUNT) return false;
    sys_params_status.saved=1u<<index;
    return true;
}

bool sys_params_request_field(const sys_field_t *field)
{
    return field && sys_params_request_save(field->group);
}

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API void sim_step(unsigned n)
{
    for (unsigned k=0; k<n; ++k) {
        sys_loop();
        for (unsigned i = 0; i < 10; ++i) {
            plant();
            axis_fast_loop();
        }

        if (enabled && axis_fb.state==AXIS_ENCODER_CALIB) {
            const float target=axis_encoder_calib_output.theta_e*(AXIS_TWO_PI_F/65536.0f);
            theta+=remainderf(target-theta,AXIS_TWO_PI_F);
            omega=0;
        }
    }
}

API void sim_init(void)
{
    axis_encoder_cfg.electrical_zero=(uint16_t)-1000;
    axis_encoder_cfg.pri_zero=(uint16_t)-1000;
    axis_encoder_cfg.sec_zero=65000;
    simulate=true;
    sim_step(130);
}

API int sim_frame(uint16_t id, const uint8_t *bytes, unsigned n, uint8_t *reply)
{
    if (id==0x601 && (n==8 || n==64) && (bytes[1] | (bytes[2]<<8))==UPDATE_INDEX) {
        com_can_frame_t f={.can_id=id,.dlc=canfd_len_to_dlc(n)};
        memcpy(f.data,bytes,n);
        if (!update_sdo_receive(&f,busy)) {
            sim_step(2);
            CHECK(update_sdo_result(&f));
        }
        memcpy(reply,f.data,8);
        return 8;
    }
    if (id==0x601 && n==8 && !bytes[3]) {
        memcpy(reply,bytes,8);
        const uint16_t idx = bytes[1] | (bytes[2]<<8);
        reply[0] = bytes[0]==CS_R ? OD_read(idx,reply+4) :
                   bytes[0]==CS_W_1 || bytes[0]==CS_W_2 || bytes[0]==CS_W_4 ?
                   od_write(idx,reply+4,bytes[0]==CS_W_1 ? 1 : bytes[0]==CS_W_2 ? 2 : 4) : CS_ERR;
        if (reply[0]==CS_W_ACK) sim_step(2);
        return 8;
    }
    if (n!=16 && n!=20) return 0;
    com_can_frame_t f={.can_id=id,.dlc=canfd_len_to_dlc(n)};
    memcpy(f.data,bytes,n);
    if (!host_pdo_exchange(&f,1)) return 0;
    CHECK(f.can_id==0x191);
    const int length=canfd_dlc_to_len(f.dlc);
    memcpy(reply,f.data,length);
    return length;
}

#ifndef PDO_SIM
static uint8_t data[20], reply[64];
static void send_action(uint16_t action)
{
    if (action) {
        uint8_t command[8]={CS_W_2,2,0x20,0,action};
        CHECK(sim_frame(0x601,command,8,reply)==8 && reply[0]==CS_W_ACK);
    }
    sim_step(10);
    CHECK(sim_frame(0x101,data,16,reply)==(axis_fb.fault_latched ? 20 : 16));
}

static void check_dictionary(void)
{
    uint8_t bytes[4];
    unsigned configs = 0;
    for (size_t i = 0; i < ODObjsCount; ++i) {
        const OD_entry_t *e = &ODList[i];
        CHECK(!i || ODList[i-1].index < e->index);
        CHECK(e->datasize==1 || e->datasize==2 || e->datasize==4);
        CHECK(e->obj || e->update_func);
        CHECK(!!(e->attribute & ATTR_RAM) != !!(e->attribute & ATTR_ROM));
        if (e->attribute & ATTR_ROM) {
            ++configs;
            CHECK(sys_field_find(e->obj,e->datasize) && OD_wait_save(e->index));
        }
        const uint8_t cs = OD_read(e->index,bytes);
        if (!(e->attribute & ATTR_R)) CHECK(cs==CS_ERR);
        else if (e->obj) {
            CHECK(cs==(e->datasize==1 ? CS_R_ACK_1 : e->datasize==2 ? CS_R_ACK_2 : CS_R_ACK_4));
            CHECK(!memcmp(bytes,e->obj,e->datasize));
        }
        for (unsigned j=e->datasize; j<4; ++j) CHECK(!bytes[j]);
        if (!(e->attribute & ATTR_W)) CHECK(od_write(e->index,bytes,e->datasize)==CS_ERR);
        CHECK(od_write(e->index,bytes,e->datasize==1 ? 2 : 1)==CS_ERR);
    }
    CHECK(configs==45 && sys_field_count==47);
    for (size_t i=0; i<sys_field_count; ++i) {
        const sys_field_t *f=&sys_fields[i];
        for (size_t j=0; j<i; ++j) {
            CHECK(strcmp(sys_fields[j].key,f->key));
            CHECK(sys_fields[j].ram!=f->ram);
        }
        unsigned bindings=0;
        for (size_t j=0; j<ODObjsCount; ++j)
            if (ODList[j].obj==f->ram && (ODList[j].attribute & ATTR_ROM)) ++bindings;
        CHECK(f->size>4 ? !bindings : bindings>0);
    }
    CHECK(!OD_wait_save(OD_CONTROL) && OD_wait_save(OD_SAVE));
    CHECK(OD_read(0,bytes)==CS_ERR && OD_read(0x2107,bytes)==CS_ERR && OD_read(0xffff,bytes)==CS_ERR);
    const uint16_t removed[] = {0x2112,0x2120,0x2500,0x2509,0x2517,0x2520,0x2530};
    for (size_t i=0; i<sizeof removed/sizeof removed[0]; ++i)
        CHECK(OD_read(removed[i],bytes)==CS_ERR);
    printf("PASS %u sorted OD entries, widths, access, removed diagnostics and unique storage keys\n",
           (unsigned)ODObjsCount);
}

int main(void)
{
    sim_init();
    check_dictionary();
    const unsigned before = writes;
    id = .125f;
    for (int sign = -1; sign <= 1; sign += 2) {
        iq = sign * .25f;
        send_action(0);
        send_action(0);
        float torque, measured;
        memcpy(&torque, reply+8, 4);
        CHECK(OD_read(0x2115,reply+36)==CS_R_ACK_4);
        memcpy(&measured, reply+36, 4);
        CHECK(axis_fb.state==AXIS_IDLE && !axis_fb.pwm_enabled && !enabled && writes==before);
        CHECK(fabsf(axis_current_measured_a.d-id)<.001f && fabsf(measured-iq)<.001f);
        CHECK(fabsf(torque-iq*axis_fb.kt_nm_a)<.001f);
        CHECK(axis_current_voltage_v.d==0 && axis_current_voltage_v.q==0);
    }
    id = iq = 0;
    sim_step(5);
    puts("PASS disabled dq and PDO torque tracking without PWM writes");
    uint8_t apply[4]={0};
    CHECK(!sim_frame(0x102,data,16,reply) && !sim_frame(0x101,data,12,reply));
    for (const char *tag="CSQ"; *tag; ++tag) {
        data[18]=*tag; data[19]='3';
        CHECK(!sim_frame(0x101,data,20,reply));
    }
    data[12]=125; data[14]=25;
    send_action(0);
    send_action(SYS_ENABLE);
    sim_step(500);
    CHECK(enabled && axis_cmd.mit.kp==1.25f && axis_cmd.mit.kd==.25f);
    CHECK(OD_read(0x2110,apply)==CS_R_ACK_4 && apply[0]==AXIS_MIT && apply[3]);
    CHECK(od_write(0x2210,apply,4)==CS_ERR);
    send_action(SYS_DISABLE);
    CHECK(!enabled && axis_cmd.mit.kp==1.25f);
    const float setpoint[] = {0.001f,0.0125f,0.03125f};
    memcpy(data,setpoint,sizeof setpoint);
    data[12]=200;
    send_action(0);
    send_action(SYS_ENABLE);
    CHECK(enabled && axis_cmd.mit.kp==2 && axis_cmd.mit.kd==.25f);
    CHECK(axis_cmd.mit.position_rad==setpoint[0] && axis_cmd.mit.speed_rad_s==setpoint[1]);
    CHECK(axis_cmd.mit.torque_nm==setpoint[2]);
    const axis_mit_cmd_t previous=axis_cmd.mit;
    CHECK(sys_request(SYS_DISABLE));
    sim_step(10);
    CHECK(!enabled && !memcmp(&axis_cmd.mit,&previous,sizeof previous));
    CHECK(sys_request(SYS_ENABLE));
    sim_step(10);
    CHECK(enabled && !memcmp(&axis_cmd.mit,&previous,sizeof previous));
    send_action(SYS_DISABLE);
    memset(data,0,sizeof data);
    send_action(0);
    apply[0]=16; apply[1]=0;
    CHECK(od_write(OD_CONTROL,apply,2)==CS_ERR);
    apply[0]=3;
    CHECK(od_write(OD_CONTROL,apply,2)==CS_ERR);
    CHECK(OD_read(0x2211,apply)==CS_ERR && OD_read(0x2118,apply)==CS_ERR);
    send_action(SYS_ZERO);
    sim_step(30);
    CHECK(!enabled && sys_fb.op[OP_ZERO]==OP_SUCCESS);
    send_action(SYS_CALIBRATE);
    sim_step(16000);
    CHECK(!enabled && OD_read(0x211c,apply)==CS_R_ACK_4);
    CHECK(sys_fb.op[OP_SAVE]==OP_SUCCESS);
    send_action(SYS_IDENTIFY);
    sim_step(26000);
    CHECK(!enabled && OD_read(0x2118,apply)==CS_R_ACK_4);
    float r;
    memcpy(&r,apply,4);
    CHECK(fabsf(r-.052f)<.002f);
    const float limit = axis_current_cfg.current_limit_a;
    const axis_offline_ident_result_t identified = axis_fb.result.motor;
    apply[0]=1;
    CHECK(od_write(OD_APPLY_MOTOR,apply,1)==CS_W_ACK);
    CHECK(!sys_apply_ident()); // 上次结果未发布前不排队
    sim_step(10);
    CHECK(sys_fb.op[OP_SAVE]==OP_SUCCESS);
    CHECK(axis_current_cfg.current_limit_a==limit && axis_current_cfg.resistance_ohm==r);
    CHECK(axis_current_cfg.ld_h==identified.ld_h && axis_current_cfg.lq_h==identified.lq_h);
    CHECK(axis_current_cfg.flux_wb==identified.flux_wb);
    CHECK(axis_fb.kt_nm_a==3.15f);
    CHECK(OD_read(0x2300,apply)==CS_R_ACK_4 && !memcmp(apply,&r,4));
    CHECK(od_write(0x2300,apply,4)==CS_W_ACK);
    sim_step(10);
    apply[0]=1;
    CHECK(od_write(0x2107,apply,1)==CS_ERR);
    puts("PASS model apply, torque calibration independent of flux and protected limits");
    send_action(SYS_ENABLE);
    CHECK(enabled);
    const float invalid=NAN;
    memcpy(data,&invalid,4);
    send_action(0);
    sim_step(10);
    CHECK(!enabled);
    memset(data,0,16);
    send_action(0);
    send_action(SYS_ENABLE);
    bad_encoder=true;
    send_action(0);
    CHECK(!enabled && axis_fb.fault==AXIS_FAULT_ENCODER);
    CHECK(axis_fb.state==AXIS_IDLE && axis_fb.fault_latched && !axis_idle(&axis_fb));
    CHECK(!sys_request(SYS_ENABLE) && !sys_request(SYS_CALIBRATE) && !sys_request(SYS_CLEAR));
    CHECK(!sys_save_request() && !sys_update_permitted());
    CHECK((test_word() & 8u) && sys_fb.phase==SYS_FAULT);
    CHECK(sim_frame(0x101,data,16,reply)==20 && reply[16]==AXIS_FAULT_ENCODER && !reply[18] && !reply[19]);
    CHECK(OD_read(0x2504,apply)==CS_R_ACK_4 && apply[0]==AXIS_FAULT_BIT(AXIS_FAULT_ENCODER));
    bad_encoder=false;
    send_action(0);
    CHECK(!axis_fb.fault_active && axis_fb.fault_latched && !sys_request(SYS_ENABLE));
    CHECK(OD_read(0x2505,apply)==CS_R_ACK_4 && apply[0]==AXIS_FAULT_BIT(AXIS_FAULT_ENCODER));
    send_action(SYS_CLEAR);
    sim_step(130);
    CHECK(axis_fb.state==AXIS_IDLE && !enabled);
    CHECK(OD_read(0x2504,apply)==CS_R_ACK_4 && !apply[0]);
    CHECK(OD_read(0x2505,apply)==CS_R_ACK_4 && !apply[0]);
    CHECK(OD_read(0x2533,apply)==CS_ERR);
    send_action(0);
    const unsigned count = starts;
    const float settle = axis_encoder_calib_cfg.settle_s;
    const float too_short = .0767f;
    memcpy(apply,&too_short,4);
    axis_encoder_calib_cfg.settle_s=too_short;
    send_action(SYS_CALIBRATE);
    send_action(0);
    CHECK(!enabled && count==starts && axis_fb.task_status==AXIS_TASK_FAILED &&
          axis_fb.task_error==AXIS_CALIB_BAD_CONFIG);
    axis_encoder_calib_cfg.settle_s=.0768f;
    CHECK(axis_encoder_calib_valid(&axis_encoder_calib_cfg));
    axis_encoder_calib_cfg.settle_s=settle;
    const float excitation=axis_offline_ident_cfg.excitation_hz;
    axis_offline_ident_cfg.excitation_hz=20;
    CHECK(axis_offline_ident_valid(&axis_offline_ident_cfg));
    axis_offline_ident_cfg.excitation_hz=1250;
    CHECK(axis_offline_ident_valid(&axis_offline_ident_cfg));
    axis_offline_ident_cfg.excitation_hz=1251;
    send_action(SYS_IDENTIFY);
    send_action(0);
    CHECK(!enabled && count==starts && axis_fb.task_status==AXIS_TASK_FAILED &&
          axis_fb.task_error==AXIS_IDENT_BAD_CONFIG);
    axis_offline_ident_cfg.excitation_hz=excitation;
    puts("PASS calibration time and identification frequency validated before PWM");
    for (unsigned task=SYS_CALIBRATE; task<=SYS_IDENTIFY; task*=4) {
        CHECK(sys_request(task));
        sim_step(16);
        CHECK(enabled && axis_fb.task_status==AXIS_TASK_RUNNING);
        CHECK(sys_request(SYS_DISABLE));
        sim_step(16);
        CHECK(!enabled && axis_fb.task_status==AXIS_TASK_INTERRUPTED);
        send_action(SYS_ENABLE);
        CHECK(enabled && axis_fb.state==AXIS_MIT);
        send_action(SYS_DISABLE);
    }
    send_action(SYS_ENABLE);
    CHECK(enabled);
    driver_delta=axis_protection_cfg.driver_trip_c-temp;
    send_action(0);
    CHECK(!enabled && reply[16]==AXIS_FAULT_TEMPERATURE);
    CHECK(axis_fb.motor_c==temp && axis_fb.driver_c==axis_protection_cfg.driver_trip_c);
    driver_delta-=axis_protection_cfg.hysteresis_c;
    sim_step(150);
    CHECK(axis_fb.fault_latched && !enabled && !sys_request(SYS_CLEAR));
    driver_delta=0;
    sim_step(150);
    CHECK(axis_idle(&axis_fb) && !enabled && sys_fb.phase==SYS_READY);
    send_action(SYS_ENABLE);
    CHECK(enabled);
    bias=axis_current_cfg.current_limit_a+10;
    send_action(0);
    CHECK(!enabled && reply[16]==AXIS_FAULT_CURRENT);
    bias=.25f;
    sim_step(150);
    CHECK(axis_fb.fault_latched && !sys_request(SYS_ENABLE));
    send_action(SYS_CLEAR);
    CHECK(axis_fb.state==AXIS_INIT && !enabled);
    sim_step(150);
    CHECK(axis_idle(&axis_fb) && !enabled);
    puts("PASS driver-only hysteresis, disabled recovery and latched overcurrent cleared via SDO");

    for (unsigned id=1;id<=127;++id) {
        for (unsigned i=0;i<id*2+4;++i) {
            bool on;
            unsigned ms = sys_led_step(SYS_LED_ON,id,i,&on);
            CHECK(on==!(i%2) && ms==(i==id*2+3?1200:i==id*2-1?450:i<id*2?180:65));
            CHECK(sys_led_step(SYS_LED_ERR,id,i,&on)==50);
            if (i<id*2) CHECK(sys_led_step(SYS_LED_OFF,id,i,&on)==(i==id*2-1?1200:180));
        }
    }
    puts("PASS MC PDO5 and SDO, zero, calibration, identification, stop and recovery");
    return 0;
}
#endif
