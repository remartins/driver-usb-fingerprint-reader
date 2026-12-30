#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct SigfmInfo SigfmInfo;
typedef struct FingerprintTemplate FingerprintTemplate;

typedef struct Cs9711Constants {
    uint16_t vid;
    uint16_t pid_primary;
    uint16_t pid_alt;
    uint8_t interface_num;
    uint8_t ep_out;
    uint8_t ep_in;
    size_t cmd_len;
    size_t recv_len_1;
    size_t recv_len_2;
    size_t frame_size;
    size_t image_width;
    size_t image_height;
    uint32_t default_wait_timeout_ms;
    uint32_t default_reset_sleep_ms;
    uint32_t default_match_threshold;
    uint8_t expected_init_response[8];
    uint8_t cmd_init[8];
    uint8_t cmd_reset[8];
    uint8_t cmd_scan[8];
} Cs9711Constants;

Cs9711Constants cs9711_get_constants(void);

int32_t cs9711_deinterleave(const uint8_t *raw, size_t raw_len,
                            uint8_t *out_pixels, size_t out_len);

int32_t cs9711_image_has_finger(const uint8_t *pixels, size_t width, size_t height);

SigfmInfo *cs9711_extract_from_raw(const uint8_t *raw, size_t raw_len);
size_t cs9711_sigfm_keypoint_count(const SigfmInfo *info);
void cs9711_sigfm_free(SigfmInfo *info);

FingerprintTemplate *cs9711_template_new(void);
void cs9711_template_free(FingerprintTemplate *tpl);
int32_t cs9711_template_add_sample(FingerprintTemplate *tpl, const SigfmInfo *sample);
size_t cs9711_template_sample_count(const FingerprintTemplate *tpl);

int32_t cs9711_template_serialize(const FingerprintTemplate *tpl,
                                  uint8_t **out_ptr, size_t *out_len);
void cs9711_bytes_free(uint8_t *ptr, size_t len);
FingerprintTemplate *cs9711_template_deserialize(const uint8_t *data, size_t len);

int32_t cs9711_template_verify(const FingerprintTemplate *tpl,
                               const SigfmInfo *probe,
                               uint32_t threshold,
                               uint32_t *out_score);

#ifdef __cplusplus
}
#endif
