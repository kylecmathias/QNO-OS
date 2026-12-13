#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct QnoRailClient QnoRailClient;

typedef struct {
    uint16_t id;
    uint8_t flags;
    uint8_t seq;
} QnoRailMeta;

typedef struct {
    int32_t slot;
    uint8_t seq;
    uint16_t fn_id;
} QnoRailCallToken;

//callback invoked when STM32 calls a bound Linux RPC fn_id; return 1 on ok, 0 on error
typedef int (*QnoRailRpcCb)(const uint8_t* args, size_t args_len, uint8_t* reply_buf, size_t reply_cap, size_t* out_reply_len, void* ctx);

//connection lifecycle
QnoRailClient* qno_rail_connect(const char* sock_path);
void qno_rail_disconnect(QnoRailClient* client);

//data plane
int qno_rail_subscribe(QnoRailClient* client, uint16_t pid);
int qno_rail_unsubscribe(QnoRailClient* client, uint16_t pid);
int qno_rail_notify(QnoRailClient* client, uint16_t pid, const uint8_t* data, size_t len, uint8_t flags);
int qno_rail_poll(QnoRailClient* client, uint16_t pid, uint8_t* dst, size_t dst_cap, size_t* out_len, QnoRailMeta* out_meta);
int qno_rail_wait(QnoRailClient* client, uint16_t pid, uint8_t* dst, size_t dst_cap, size_t* out_len, int32_t timeout_ms, QnoRailMeta* out_meta);
int qno_rail_transmit(QnoRailClient* client, uint16_t pid, const uint8_t* req, size_t req_len, uint8_t* res_buf, size_t res_cap, size_t* out_len, uint32_t timeout_ms, uint8_t req_flags);
int qno_rail_respond(QnoRailClient* client, uint16_t pid, uint8_t req_seq, const uint8_t* reply, size_t reply_len, uint8_t flags);

//RPC plane (vtable indexed by fn_id)
int qno_rail_bind(QnoRailClient* client, uint16_t fn_id, QnoRailRpcCb cb, void* ctx);
int qno_rail_unbind(QnoRailClient* client, uint16_t fn_id);
int qno_rail_trigger(QnoRailClient* client, uint16_t fn_id, const uint8_t* args, size_t args_len);
int qno_rail_call(QnoRailClient* client, uint16_t fn_id, const uint8_t* args, size_t args_len, uint8_t* ret_buf, size_t ret_cap, size_t* out_ret_len, uint32_t timeout_ms);
QnoRailCallToken qno_rail_call_async(QnoRailClient* client, uint16_t fn_id, const uint8_t* args, size_t args_len);
int qno_rail_collect(QnoRailClient* client, QnoRailCallToken* token, uint8_t* ret_buf, size_t ret_cap, size_t* out_ret_len);
void qno_rail_cancel(QnoRailClient* client, QnoRailCallToken* token);

#ifdef __cplusplus
}
#endif
