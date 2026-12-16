// Offline adapter for verify_c3.py. stdin carries length-prefixed SDO requests.
#define PDO_SIM
#include "pdo_test.c"
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

static void dump(const char *path, const void *value, size_t size)
{
    FILE *file=fopen(path,"wb");
    CHECK(file && fwrite(value,1,size,file)==size && !fclose(file));
}

int main(int argc,char **argv)
{
    CHECK(argc==3);
#ifdef _WIN32
    CHECK(_setmode(_fileno(stdin),_O_BINARY)!=-1);
    CHECK(_setmode(_fileno(stdout),_O_BINARY)!=-1);
#endif
    sim_init();
    int n;
    while ((n=getchar())!=EOF) {
        uint8_t data[64],reply[64];
        CHECK(n==8 || n==64);
        CHECK(fread(data,1,n,stdin)==(size_t)n);
        CHECK(sim_frame(0x601,data,n,reply)==8);
        CHECK(fwrite(reply,1,8,stdout)==8 && !fflush(stdout));
        sim_step(10);
        CHECK(!enabled && !starts && axis_fb.state==AXIS_IDLE);
    }
    CHECK(sys_update_state()==UPDATE_RESTART && c3_request_valid(update_port.request));
    dump(argv[1],update_port.stage,update_port.request->length);
    dump(argv[2],update_port.request,sizeof *update_port.request);
    return 0;
}
