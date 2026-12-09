// Host integration test: includes camera_recv.c directly to reach its static callbacks.
#include "../main/camera_recv.c"
#include <assert.h>
#include <stdlib.h>

/* ---- stubs for the ESP-IDF symbols ---- */
const char *esp_err_to_name(esp_err_t e){ (void)e; return "err"; }
static int64_t fake_us = 10000000;
int64_t esp_timer_get_time(void){ return fake_us; }
void *heap_caps_malloc(size_t n, unsigned c){ (void)c; return malloc(n); }
esp_err_t esp_read_mac(uint8_t *m, esp_mac_type_t t){ (void)t; memset(m,0xAA,6); return 0; }
int xTaskCreate(void(*f)(void*),const char*n,unsigned s,void*a,unsigned p,TaskHandle_t*h){(void)f;(void)n;(void)s;(void)a;(void)p; *h=(void*)1; return 1;}
uint32_t ulTaskNotifyTake(int a,uint32_t b){(void)a;(void)b;return 0;}
int xTaskNotifyGive(TaskHandle_t t){(void)t;return 1;}
void vTaskDelay(uint32_t t){(void)t;}
esp_err_t esp_wifi_get_mac(wifi_interface_t i,uint8_t m[6]){(void)i; for(int k=0;k<6;k++)m[k]=0x10+k; return 0;}
esp_err_t esp_wifi_set_promiscuous_filter(const wifi_promiscuous_filter_t*f){(void)f;return 0;}
esp_err_t esp_wifi_set_promiscuous_rx_cb(void(*f)(void*,wifi_promiscuous_pkt_type_t)){(void)f;return 0;}
esp_err_t esp_wifi_set_promiscuous(int e){(void)e;return 0;}
esp_err_t esp_now_init(void){return 0;} esp_err_t esp_now_deinit(void){return 0;}
esp_err_t esp_now_register_recv_cb(void(*f)(const esp_now_recv_info_t*,const uint8_t*,int)){(void)f;return 0;}
esp_err_t esp_now_unregister_recv_cb(void){return 0;}
esp_err_t esp_now_add_peer(const esp_now_peer_info_t*p){(void)p;return 0;}
int esp_now_is_peer_exist(const uint8_t*m){(void)m;return 0;}
static char last_tx[64]; static int tx_count;
esp_err_t esp_now_send(const uint8_t*m,const uint8_t*d,size_t n){(void)m; memset(last_tx,0,64); memcpy(last_tx,d,n<63?n:63); tx_count++; return 0;}
esp_err_t wifi_app_radio_acquire(uint8_t c){(void)c;return 0;}
void wifi_app_radio_release(void){}
bool camera_ble_available(void){return false;} void camera_ble_start(void){} void camera_ble_stop(void){} const char*camera_ble_state(void){return "off";}
/* fake tjpgd: 640x480 image so the scale logic is exercised */
static unsigned fake_w=640, fake_h=480; static int last_scale=-1;
JRESULT jd_prepare(JDEC*jd, unsigned(*in)(JDEC*,uint8_t*,unsigned), void*pool, unsigned sz, void*dev){(void)in;(void)pool;(void)sz; jd->width=fake_w; jd->height=fake_h; jd->device=dev; return JDR_OK;}
JRESULT jd_decomp(JDEC*jd, unsigned(*out)(JDEC*,void*,JRECT*), uint8_t scale){
    last_scale=scale; unsigned w=jd->width>>scale,h=jd->height>>scale;
    static uint16_t blk[16*16]; for(int i=0;i<256;i++)blk[i]=0x1234;
    for(unsigned y=0;y<h;y+=16) for(unsigned x=0;x<w;x+=16){ JRECT r={x,x+15,y,y+15}; out(jd,blk,&r);} return JDR_OK; }

static int fails=0;
#define CHECK(c) do{ if(!(c)){printf("FAIL %d: %s\n",__LINE__,#c);fails++;} }while(0)

static uint8_t *mkjpeg(uint32_t n,unsigned seed){uint8_t*p=malloc(n);srand(seed);for(uint32_t i=0;i<n;i++)p[i]=rand();p[0]=0xFF;p[1]=0xD8;return p;}

// build an 802.11 data frame around `payload`
static void inject(const uint8_t *dst, bool qos, const uint8_t *payload, uint32_t plen){
    uint32_t hdr = qos ? 26 : 24;
    wifi_promiscuous_pkt_t *pk = calloc(1, sizeof(*pk) + hdr + plen + 4);
    uint8_t *p = pk->payload;
    p[0] = qos ? 0x88 : 0x08;  p[1] = 0x08; /* retry flag set: old code dropped these */
    memcpy(p+4, dst, 6); memset(p+10, 0x55, 6); memset(p+16, 0x55, 6);
    memcpy(p+hdr, payload, plen);
    pk->rx_ctrl.sig_len = hdr + plen + 4;
    wifi_promiscuous_rx_cb(pk, WIFI_PKT_DATA);
    free(pk);
}

int main(void){
    memset(s_watch_mac,0,6); for(int k=0;k<6;k++) s_watch_mac[k]=0x10+k;
    uint8_t ours[6]; memcpy(ours,s_watch_mac,6);
    start_camera_stream(); CHECK(s_task && s_want_run);
    reconcile(CAM_XPORT_ALL);
    CHECK(s_raw_on && s_now_on && !s_ble_on && s_ready_buf && s_decode_buf);
    static uint8_t canvas[CAM_WIDTH*CAM_HEIGHT*2]; canvas_buffer = canvas;

    // 1. legacy "CAM" frame over raw Wi-Fi, broadcast, retry flag set
    uint32_t n=7000; uint8_t *j=mkjpeg(n,1);
    int total=(n+1299)/1300;
    for(int i=0;i<total;i++){
        uint16_t len=(i==total-1)? n-i*1300 : 1300; uint8_t pk[9+1300];
        memcpy(pk,"CAM",3); memcpy(pk+3,&(uint16_t){i},2); memcpy(pk+5,&(uint16_t){total},2); memcpy(pk+7,&len,2); memcpy(pk+9,j+i*1300,len);
        inject(BROADCAST_MAC,false,pk,9+len);
    }
    CHECK(new_frame_ready); CHECK(s_ready_len==n); CHECK(!memcmp(s_ready_buf,j,n));
    CHECK(is_camera_connected());
    CHECK(camera_render_frame()); CHECK(last_scale==1);            // 640x480 -> 1/2 scale = 320x240
    CHECK(latest_frame_len==n && !memcmp(latest_frame_buffer,j,n));
    CHECK(canvas[0]==0x34||canvas[0]==0x12);                        // pixels landed
    CHECK(!new_frame_ready);

    // 2. robot protocol, unicast to the watch, QoS header
    for(int i=0;i<(int)((n+999)/1000);i++){
        uint16_t len=(i==(int)((n+999)/1000)-1)? n-i*1000 : 1000; uint8_t pk[12+1000];
        uint32_t magic=0xCAFEBABE; uint16_t fid=42, idx=i, tot=(n+999)/1000;
        memcpy(pk,&magic,4); memcpy(pk+4,&fid,2); memcpy(pk+6,&idx,2); memcpy(pk+8,&tot,2); memcpy(pk+10,&len,2); memcpy(pk+12,j+i*1000,len);
        inject(ours,true,pk,12+len);
    }
    CHECK(new_frame_ready && s_ready_len==n && !memcmp(s_ready_buf,j,n));
    camera_render_frame();

    // 3. frame for somebody else is ignored
    uint32_t before=s_x[XI_RAW].frames; uint8_t other[6]={1,2,3,4,5,6};
    uint8_t pk3[9+10]; memcpy(pk3,"CAM",3); memset(pk3+3,0,16); inject(other,false,pk3,19);
    CHECK(s_x[XI_RAW].frames==before && s_x[XI_RAW].pkts>0);

    // 4. ESP-NOW "CV" v2 with 230 B chunks
    uint32_t base=s_x[XI_NOW].frames; int cs=230; int tt=(n+cs-1)/cs;
    for(int i=0;i<tt;i++){
        uint16_t len=(i==tt-1)? n-i*cs : cs; uint8_t pk[12+230]; pk[0]='C';pk[1]='V';pk[2]=2;pk[3]=0;
        uint16_t fid=7, idx=i, tot=tt, c=cs; memcpy(pk+4,&fid,2);memcpy(pk+6,&idx,2);memcpy(pk+8,&tot,2);memcpy(pk+10,&c,2); memcpy(pk+12,j+i*cs,len);
        esp_now_recv_info_t info={ours,ours}; esp_now_recv_cb(&info,pk,12+len);
    }
    CHECK(s_x[XI_NOW].frames==base+1 && !memcmp(s_ready_buf,j,n));

    // 5. handshakes: pyCAM_ACK -> STR_1 ; ROBOT_PAIR_REQ -> WATCH_PAIR_ACK
    uint8_t cam[6]={9,9,9,9,9,1}; esp_now_recv_info_t inf={cam,ours};
    esp_now_recv_cb(&inf,(const uint8_t*)"pyCAM_ACK",9); service_handshakes();
    CHECK(!strcmp(last_tx,"pyCAM_STR_1")); CHECK(s_cam_known);
    pairing_packet_t pp; memset(&pp,0,sizeof pp); strcpy(pp.message,"ROBOT_PAIR_REQ"); memset(pp.mac_addr,7,6);
    esp_now_recv_cb(&inf,(const uint8_t*)&pp,sizeof pp); service_handshakes();
    CHECK(!strncmp(last_tx,"WATCH_PAIR_ACK",14));

    // 6. discovery alternates the two hello strings
    send_discovery(); char a[64]; strcpy(a,last_tx); send_discovery();
    CHECK(strcmp(a,last_tx)!=0);

    // 7. link timeout, stop
    fake_us += 3500LL*1000; CHECK(!is_camera_connected());
    stop_camera_stream(); CHECK(!s_want_run); reconcile(0); CHECK(!s_raw_on && !s_now_on && !s_radio);

    // 8. mode cycling skips BLE when unavailable; diag text sane
    camera_set_transports(CAM_XPORT_ALL); CHECK(camera_cycle_transports()==CAM_XPORT_WIFI_RAW);
    CHECK(camera_cycle_transports()==CAM_XPORT_ESPNOW); CHECK(camera_cycle_transports()==CAM_XPORT_ALL);
    printf("--- diag ---\n%s", camera_diag_text());

    // 9. image smaller than canvas does not overflow
    fake_w=100; fake_h=60; s_last_w=0; new_frame_ready=true; s_ready_len=n; start_camera_stream();
    CHECK(camera_render_frame());
    // 10. image bigger than canvas AND scale unsupported-> clipped, no overflow (ASan guards this)
    fake_w=2000; fake_h=2000; new_frame_ready=true; CHECK(camera_render_frame());

    printf(fails?"\n%d FAILURES\n":"\nALL INTEGRATION TESTS PASSED\n",fails); return fails!=0;
}
