// Run the real CAN task on a deterministic input queue, without a CAN controller.
#define CAN_TASK_TEST
#define PDO_SIM
#include "pdo_test.c"

static unsigned resets;
int xQueueReset(QueueHandle_t queue)
{
    CHECK(queue == com_can_rx_queue);
    ++resets;
    return pdPASS;
}

static bool irq_enabled, sent, refuse_tx;
static com_can_frame_t response;
static void enable_irq(void) { irq_enabled = true; }
static bool send_fifo(com_can_frame_t *frame)
{
    if (refuse_tx) { refuse_tx=false; return false; }
    CHECK(!sent);
    response = *frame;
    sent = true;
    return true;
}
const com_can_ops_t com_can_ops = {enable_irq,send_fifo};

QueueHandle_t xQueueCreateStatic(unsigned count, unsigned size, void *store, StaticQueue_t *queue)
{
    CHECK(count == RX_QUEUE_DEPTH && size == sizeof(com_can_frame_t) && store && queue);
    return queue;
}

static void expect_sdo(unsigned cs)
{
    CHECK(sent && response.can_id == 0x580 + node_id && response.dlc == 8 && response.data[0] == cs);
}
static void expect_pdo(unsigned length)
{
    CHECK(sent && response.can_id == 0x190 + node_id && canfd_dlc_to_len(response.dlc) == length);
}

int xQueueReceive(QueueHandle_t queue, void *output, unsigned timeout)
{
    static unsigned step;
    CHECK(irq_enabled && queue == com_can_rx_queue && (timeout == portMAX_DELAY || timeout == 1u));
    sim_step(10);
    if (timeout == 1u) return 0;
    com_can_frame_t pdo = {.can_id=0x100+node_id, .dlc=10};
    com_can_frame_t sdo = {.can_id=0x600+node_id, .dlc=8, .data={CS_W_2,2,0x20,0,1}};
    com_can_frame_t update = {.can_id=0x600+node_id, .dlc=8, .data={CS_W_4,0x50,0x1f,UPDATE_BEGIN,100}};
    com_can_frame_t *next = &pdo;
    switch (step++) {
    case 0: pdo.can_id ^= 1; break;
    case 1: CHECK(!sent && !enabled); pdo.dlc=12; break;
    case 2: CHECK(!sent && !enabled); pdo.dlc=11; break;
    case 3: CHECK(!sent && !enabled); next=&sdo; sdo.data[4]=16; break;
    case 4: expect_sdo(CS_ERR); CHECK(!enabled); break;
    case 5: expect_pdo(16); CHECK(!enabled); next=&sdo; break;
    case 6: expect_sdo(CS_W_ACK); CHECK(enabled && axis_fb.state==AXIS_MIT); break;
    case 7: expect_pdo(16); next=&sdo; sdo.data[4]=8; break;
    case 8: expect_sdo(CS_ERR); CHECK(enabled && axis_fb.state==AXIS_MIT); break;
    case 9: expect_pdo(16); next=&sdo; sdo.data[4]=2; break;
    case 10: expect_sdo(CS_W_ACK); CHECK(!enabled); next=&sdo; sdo.data[4]=4; break;
    case 11: expect_sdo(CS_W_ACK); CHECK(!enabled && axis_fb.task==AXIS_TASK_ZERO);
             next=&sdo; sdo.data[4]=8; break;
    case 12: expect_sdo(CS_W_ACK); CHECK(enabled && axis_fb.state==AXIS_ENCODER_CALIB);
             next=&sdo; sdo.data[4]=2; break;
    case 13: expect_sdo(CS_W_ACK); CHECK(!enabled && axis_fb.task_status==AXIS_TASK_INTERRUPTED);
             next=&sdo; sdo.data[3]=1; break;
    case 14: expect_sdo(CS_ERR); CHECK(!enabled); next=&sdo;
             sdo.data[0]=CS_R; sdo.data[1]=0x40; break;
    case 15: expect_sdo(CS_R_ACK_1); CHECK(response.data[4]==node_id && !enabled);
             next=&sdo; sdo.data[0]=CS_W_1; sdo.data[1]=4; sdo.data[2]=0x21; break;
    case 16: expect_sdo(CS_W_ACK); next=&sdo; sdo.data[0]=CS_R; sdo.data[1]=4; sdo.data[2]=0x21; break;
    case 17: expect_sdo(CS_R_ACK_1); CHECK(response.data[4]==OP_SUCCESS);
             next=&sdo; sdo.data[0]=CS_R; sdo.data[1]=0; sdo.data[2]=0x21; break;
    case 18: expect_sdo(CS_R_ACK_2); CHECK(response.data[4]&1);
             next=&update; update.data[0]=CS_R; update.data[3]=0; break;
    case 19: expect_sdo(CS_R_ACK_4); CHECK(!response.data[4]); next=&update; break;
    case 20: expect_sdo(CS_W_ACK); next=&update;
             update.data[0]=UPDATE_DATA_CS; update.data[3]=UPDATE_BLOCK; update.data[4]=0; break;
    case 21: expect_sdo(CS_ERR); next=&update; update.dlc=15;
             update.data[0]=UPDATE_DATA_CS; update.data[3]=UPDATE_BLOCK; update.data[4]=0; break;
    case 22: expect_sdo(CS_W_ACK); CHECK(response.data[4]==56); next=&update;
             update.data[0]=CS_W_1; update.data[3]=UPDATE_ABORT; update.data[4]=1; break;
    case 23: expect_sdo(CS_W_ACK); CHECK(sys_update_state()==UPDATE_IDLE && !enabled);
             next=&sdo; break;
    case 24: expect_sdo(CS_W_ACK); CHECK(enabled);
             com_can_rx_lost(); next=&sdo; break;
    case 25: CHECK(!sent && !enabled && resets==1);
             com_can_rx_lost(); next=&sdo; break;
    case 26: CHECK(!sent && !enabled && resets==2); refuse_tx=true; break;
    case 27: CHECK(!sent && !enabled && !refuse_tx);
             next=&sdo; sdo.data[0]=CS_R; sdo.data[1]=0; sdo.data[2]=0x24; break;
    case 28: expect_sdo(CS_ERR); break;
    case 29: expect_pdo(16);
             printf("PASS CAN task dispatch, SDO controls, PDO5, node %u\n",(unsigned)node_id);
             exit(0);
    default: abort();
    }
    sent = false;
    memcpy(output, next, sizeof(*next));
    return pdPASS;
}

int main(int argc, char **argv)
{
    CHECK(argc==2);
    node_id=(uint16_t)atoi(argv[1]);
    sim_init();
    com_can_init();
    CHECK(com_can_rx_queue && !irq_enabled);
    com_can_task(NULL);
    return 1;
}
