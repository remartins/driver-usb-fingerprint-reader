/*
 * libfprint-2-tod-1 GObject shim for the Rust CS9711 driver & SIGFM matcher.
 *
 * SPDX-License-Identifier: LGPL-2.1-or-later
 */

#define FP_COMPONENT "cs9711-tod"

#include "drivers_api.h"
#include "cs9711_core.h"

#include <gmodule.h>
#include <string.h>

#define CS9711_NR_ENROLL_STAGES 10
#define CS9711_MIN_ENROLL_KEYPOINTS 8
#define CS9711_MIN_VERIFY_KEYPOINTS 5
#define CS9711_FRAME_SIZE 8024

struct _FpDeviceCs9711Tod
{
  FpDevice parent;

  Cs9711Constants c;
  guint8          raw_buf[CS9711_FRAME_SIZE];
  gboolean        initialized;

  /* Active enroll state */
  FingerprintTemplate *enroll_tpl;
  gint                 enroll_stage;

  /* Pending scan action cleanup */
  gboolean active_is_cancel;
};

G_DECLARE_FINAL_TYPE (FpDeviceCs9711Tod, fpi_device_cs9711_tod,
                      FPI, DEVICE_CS9711_TOD, FpDevice)
G_DEFINE_TYPE (FpDeviceCs9711Tod, fpi_device_cs9711_tod, FP_TYPE_DEVICE)

static const FpIdEntry id_table[] = {
  { .vid = 0x2541, .pid = 0x0236, },
  { .vid = 0x2541, .pid = 0x9711, },
  { .vid = 0,      .pid = 0,      .driver_data = 0 },
};

static void start_scan_ssm (FpDevice *dev);

/* ---------------------- Helpers ---------------------- */

static void
send_cmd_sync (FpDevice *dev, const guint8 *cmd, GError **error)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  g_autoptr(FpiUsbTransfer) transfer = fpi_usb_transfer_new (dev);
  guint8 *buf = g_memdup2 (cmd, self->c.cmd_len);

  transfer->short_is_error = FALSE;
  fpi_usb_transfer_fill_bulk_full (transfer, self->c.ep_out, buf, self->c.cmd_len, g_free);
  fpi_usb_transfer_submit_sync (transfer, self->c.default_wait_timeout_ms, error);
}

static FingerprintTemplate *
deserialize_fp_print (FpPrint *print, GError **error)
{
  g_autoptr(GVariant) data = NULL;
  gconstpointer bytes = NULL;
  gsize len = 0;
  FingerprintTemplate *tpl;

  g_object_get (print, "fpi-data", &data, NULL);
  if (data == NULL)
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_DATA_INVALID,
                   "CS9711 print has no fpi-data");
      return NULL;
    }

  bytes = g_variant_get_fixed_array (data, &len, sizeof (guint8));
  if (bytes == NULL || len == 0)
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_DATA_INVALID,
                   "CS9711 print fpi-data is empty");
      return NULL;
    }

  tpl = cs9711_template_deserialize ((const uint8_t *) bytes, len);
  if (tpl == NULL)
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_DATA_INVALID,
                   "CS9711 template deserialization failed (corrupt data or CRC mismatch)");
      return NULL;
    }

  return tpl;
}

static gboolean
serialize_into_fp_print (FpPrint *print, FingerprintTemplate *tpl, GError **error)
{
  uint8_t *out_ptr = NULL;
  size_t out_len = 0;
  GVariant *variant;

  if (cs9711_template_serialize (tpl, &out_ptr, &out_len) != 0 || out_ptr == NULL)
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_GENERAL,
                   "Failed to serialize CS9711 template");
      return FALSE;
    }

  variant = g_variant_new_fixed_array (G_VARIANT_TYPE_BYTE, out_ptr, out_len, 1);
  fpi_print_set_type (print, FPI_PRINT_RAW);
  fpi_print_set_device_stored (print, FALSE);
  g_object_set (print, "fpi-data", variant, NULL);

  cs9711_bytes_free (out_ptr, out_len);
  return TRUE;
}

static void
complete_current_action_error (FpDevice *dev, GError *error)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  FpiDeviceAction action = fpi_device_get_current_action (dev);

  fpi_device_report_finger_status_changes (dev,
                                           FP_FINGER_STATUS_NONE,
                                           FP_FINGER_STATUS_NEEDED | FP_FINGER_STATUS_PRESENT);

  if (self->enroll_tpl != NULL)
    {
      cs9711_template_free (self->enroll_tpl);
      self->enroll_tpl = NULL;
    }
  self->enroll_stage = 0;

  if (action == FPI_DEVICE_ACTION_NONE)
    {
      g_clear_error (&error);
      return;
    }
  fpi_device_action_error (dev, error);
}

static void
handle_captured_frame (FpDevice *dev)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  FpiDeviceAction action = fpi_device_get_current_action (dev);
  SigfmInfo *probe = cs9711_extract_from_raw (self->raw_buf, self->c.frame_size);
  size_t kps = probe ? cs9711_sigfm_keypoint_count (probe) : 0;

  fpi_device_report_finger_status_changes (dev,
                                           FP_FINGER_STATUS_NONE,
                                           FP_FINGER_STATUS_NEEDED | FP_FINGER_STATUS_PRESENT);

  if (action == FPI_DEVICE_ACTION_ENROLL)
    {
      FpPrint *print = NULL;
      fpi_device_get_enroll_data (dev, &print);

      if (probe == NULL || kps < CS9711_MIN_ENROLL_KEYPOINTS)
        {
          GError *retry = fpi_device_retry_new_msg (
              FP_DEVICE_RETRY_CENTER_FINGER,
              "Digital fraca (%zu pontos). Pressione o dedo com mais firmeza.", kps);
          cs9711_sigfm_free (probe);
          fpi_device_enroll_progress (dev, self->enroll_stage, NULL, retry);
          if (!fpi_device_action_is_cancelled (dev))
            start_scan_ssm (dev);
          return;
        }

      if (self->enroll_tpl == NULL)
        self->enroll_tpl = cs9711_template_new ();

      cs9711_template_add_sample (self->enroll_tpl, probe);
      cs9711_sigfm_free (probe);
      self->enroll_stage += 1;

      fp_dbg ("CS9711 enroll stage %d/%d (keypoints=%zu)",
              self->enroll_stage, CS9711_NR_ENROLL_STAGES, kps);

      fpi_device_enroll_progress (dev, self->enroll_stage, print, NULL);

      if (self->enroll_stage >= CS9711_NR_ENROLL_STAGES)
        {
          GError *err = NULL;
          gboolean ok = serialize_into_fp_print (print, self->enroll_tpl, &err);
          cs9711_template_free (self->enroll_tpl);
          self->enroll_tpl = NULL;
          self->enroll_stage = 0;

          if (ok)
            fpi_device_enroll_complete (dev, g_object_ref (print), NULL);
          else
            fpi_device_enroll_complete (dev, NULL, err);
        }
      else if (!fpi_device_action_is_cancelled (dev))
        {
          start_scan_ssm (dev);
        }
      return;
    }

  if (action == FPI_DEVICE_ACTION_VERIFY)
    {
      FpPrint *enrolled = NULL;
      GError *err = NULL;
      FingerprintTemplate *tpl = NULL;
      uint32_t score = 0;
      int32_t matched;

      fpi_device_get_verify_data (dev, &enrolled);

      if (probe == NULL || kps < CS9711_MIN_VERIFY_KEYPOINTS)
        {
          cs9711_sigfm_free (probe);
          fpi_device_verify_report (dev, FPI_MATCH_FAIL, NULL,
                                    fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER));
          fpi_device_verify_complete (dev, NULL);
          return;
        }

      tpl = deserialize_fp_print (enrolled, &err);
      if (tpl == NULL)
        {
          cs9711_sigfm_free (probe);
          fpi_device_verify_complete (dev, err);
          return;
        }

      matched = cs9711_template_verify (tpl, probe, 0, &score);
      cs9711_template_free (tpl);
      cs9711_sigfm_free (probe);

      fp_dbg ("CS9711 verify matched=%d score=%u keypoints=%zu", matched, score, kps);

      if (matched == 1)
        fpi_device_verify_report (dev, FPI_MATCH_SUCCESS, enrolled, NULL);
      else
        fpi_device_verify_report (dev, FPI_MATCH_FAIL, NULL, NULL);

      fpi_device_verify_complete (dev, NULL);
      return;
    }

  if (action == FPI_DEVICE_ACTION_IDENTIFY)
    {
      GPtrArray *prints = NULL;
      FpPrint *best_print = NULL;
      uint32_t best_score = 0;
      guint i;

      fpi_device_get_identify_data (dev, &prints);

      if (probe == NULL || kps < CS9711_MIN_VERIFY_KEYPOINTS)
        {
          cs9711_sigfm_free (probe);
          fpi_device_identify_report (dev, NULL, NULL,
                                      fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER));
          fpi_device_identify_complete (dev, NULL);
          return;
        }

      for (i = 0; prints != NULL && i < prints->len; i++)
        {
          FpPrint *candidate = g_ptr_array_index (prints, i);
          FingerprintTemplate *tpl = deserialize_fp_print (candidate, NULL);
          uint32_t score = 0;
          int32_t matched;

          if (tpl == NULL)
            continue;

          matched = cs9711_template_verify (tpl, probe, 0, &score);
          cs9711_template_free (tpl);
          if (matched == 1 && score > best_score)
            {
              best_score = score;
              best_print = candidate;
            }
        }

      cs9711_sigfm_free (probe);
      fp_dbg ("CS9711 identify best_match=%p best_score=%u", best_print, best_score);
      fpi_device_identify_report (dev, best_print, NULL, NULL);
      fpi_device_identify_complete (dev, NULL);
      return;
    }

  cs9711_sigfm_free (probe);
}

/* ---------------------- INIT SSM ---------------------- */

enum {
  M_INIT_SEND = 0,
  M_INIT_RECOVER_READ_1,
  M_INIT_RECOVER_RESET,
  M_INIT_RECOVER_READ_2,
  M_INIT_RECOVER_INIT,
  M_INIT_READ_STATUS,
  M_INIT_COUNT,
};

static void
on_init_read_cb (FpiUsbTransfer *transfer,
                 FpDevice       *dev,
                 gpointer        user_data,
                 GError         *error)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  gboolean ignore_mismatch = (user_data != NULL);

  if (error != NULL)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (!ignore_mismatch && transfer->actual_length != (gssize) self->c.cmd_len)
    {
      fpi_ssm_mark_failed (
          transfer->ssm,
          fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                    "CS9711 init expected %zu bytes, got %ld",
                                    self->c.cmd_len, (long) transfer->actual_length));
      return;
    }

  if (!ignore_mismatch &&
      memcmp (transfer->buffer, self->c.expected_init_response, self->c.cmd_len) != 0)
    {
      fp_warn ("CS9711 unexpected init response; continuing");
    }

  fpi_ssm_next_state (transfer->ssm);
}

static void
init_ssm_run (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  GError *error = NULL;
  FpiUsbTransfer *transfer;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case M_INIT_SEND:
      send_cmd_sync (dev, self->c.cmd_init, &error);
      if (error != NULL)
        {
          if (g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
            {
              g_error_free (error);
              fpi_ssm_next_state (ssm);
            }
          else
            {
              fpi_ssm_mark_failed (ssm, error);
            }
        }
      else
        {
          fpi_ssm_jump_to_state (ssm, M_INIT_READ_STATUS);
        }
      break;

    case M_INIT_RECOVER_READ_1:
    case M_INIT_RECOVER_READ_2:
      transfer = fpi_usb_transfer_new (dev);
      transfer->short_is_error = FALSE;
      transfer->ssm = ssm;
      fpi_usb_transfer_fill_bulk (transfer, self->c.ep_in, self->c.recv_len_1);
      fpi_usb_transfer_submit (transfer, self->c.default_wait_timeout_ms,
                               NULL, on_init_read_cb, GINT_TO_POINTER (1));
      break;

    case M_INIT_RECOVER_RESET:
      send_cmd_sync (dev, self->c.cmd_reset, &error);
      if (error != NULL)
        fpi_ssm_mark_failed (ssm, error);
      else
        fpi_ssm_next_state (ssm);
      break;

    case M_INIT_RECOVER_INIT:
      send_cmd_sync (dev, self->c.cmd_init, &error);
      if (error != NULL)
        fpi_ssm_mark_failed (ssm, error);
      else
        fpi_ssm_next_state (ssm);
      break;

    case M_INIT_READ_STATUS:
      transfer = fpi_usb_transfer_new (dev);
      transfer->short_is_error = FALSE;
      transfer->ssm = ssm;
      fpi_usb_transfer_fill_bulk (transfer, self->c.ep_in, self->c.recv_len_1);
      fpi_usb_transfer_submit (transfer, self->c.default_wait_timeout_ms,
                               NULL, on_init_read_cb, NULL);
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
on_init_complete (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  if (error != NULL)
    {
      complete_current_action_error (dev, error);
      return;
    }
  self->initialized = TRUE;
  start_scan_ssm (dev);
}

/* ---------------------- SCAN SSM ---------------------- */

enum {
  M_SCAN_SLEEP = 0,
  M_SCAN_ARM_AND_TRIGGER,
  M_SCAN_WAIT_BLOCK1,
  M_SCAN_READ_BLOCK2,
  M_SCAN_POST_RESET,
  M_SCAN_DONE,
  M_SCAN_COUNT,
};

static void
on_scan_read_cb (FpiUsbTransfer *transfer,
                 FpDevice       *dev,
                 gpointer        user_data,
                 GError         *error)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  gint block_num = GPOINTER_TO_INT (user_data);
  gsize expected = (block_num == 1) ? self->c.recv_len_1 : self->c.recv_len_2;
  guint8 *dest = (block_num == 1) ? self->raw_buf : (self->raw_buf + self->c.recv_len_1);

  if (error != NULL)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (transfer->actual_length != (gssize) expected)
    {
      fpi_ssm_mark_failed (
          transfer->ssm,
          fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_INVALID,
                                    "CS9711 block %d expected %zu bytes, got %ld",
                                    block_num, expected, (long) transfer->actual_length));
      return;
    }

  memcpy (dest, transfer->buffer, expected);
  if (block_num == 1)
    fpi_device_report_finger_status_changes (dev,
                                             FP_FINGER_STATUS_PRESENT,
                                             FP_FINGER_STATUS_NEEDED);
  fpi_ssm_next_state (transfer->ssm);
}

static void
scan_ssm_run (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  FpiUsbTransfer *transfer;
  GError *error = NULL;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case M_SCAN_SLEEP:
      fpi_ssm_next_state_delayed (ssm, self->c.default_reset_sleep_ms);
      break;

    case M_SCAN_ARM_AND_TRIGGER:
      transfer = fpi_usb_transfer_new (dev);
      transfer->short_is_error = FALSE;
      transfer->ssm = ssm;
      fpi_usb_transfer_fill_bulk (transfer, self->c.ep_in, self->c.recv_len_1);
      fpi_usb_transfer_submit (transfer, 0,
                               fpi_device_get_cancellable (dev),
                               on_scan_read_cb, GINT_TO_POINTER (1));

      send_cmd_sync (dev, self->c.cmd_scan, &error);
      fpi_device_report_finger_status_changes (dev,
                                               FP_FINGER_STATUS_NEEDED,
                                               FP_FINGER_STATUS_PRESENT);
      if (error != NULL)
        fpi_ssm_mark_failed (ssm, error);
      else
        fpi_ssm_next_state (ssm);
      break;

    case M_SCAN_WAIT_BLOCK1:
      /* Advanced by on_scan_read_cb(block=1) */
      break;

    case M_SCAN_READ_BLOCK2:
      transfer = fpi_usb_transfer_new (dev);
      transfer->short_is_error = FALSE;
      transfer->ssm = ssm;
      fpi_usb_transfer_fill_bulk (transfer, self->c.ep_in, self->c.recv_len_1);
      fpi_usb_transfer_submit (transfer, self->c.default_wait_timeout_ms,
                               fpi_device_get_cancellable (dev),
                               on_scan_read_cb, GINT_TO_POINTER (2));
      break;

    case M_SCAN_POST_RESET:
      send_cmd_sync (dev, self->c.cmd_reset, &error);
      g_clear_error (&error);
      fpi_ssm_next_state (ssm);
      break;

    case M_SCAN_DONE:
      fpi_ssm_mark_completed (ssm);
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
on_scan_complete (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  if (error != NULL)
    {
      complete_current_action_error (dev, error);
      return;
    }

  handle_captured_frame (dev);
}

static void
start_scan_ssm (FpDevice *dev)
{
  FpiSsm *ssm = fpi_ssm_new (dev, scan_ssm_run, M_SCAN_COUNT);
  fpi_ssm_start (ssm, on_scan_complete);
}

static void
start_action (FpDevice *dev)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  if (!self->initialized)
    {
      FpiSsm *ssm = fpi_ssm_new (dev, init_ssm_run, M_INIT_COUNT);
      fpi_ssm_start (ssm, on_init_complete);
    }
  else
    {
      start_scan_ssm (dev);
    }
}

/* ---------------------- FpDevice vfuncs ---------------------- */

static void
dev_open (FpDevice *dev)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  GError *error = NULL;

  g_usb_device_claim_interface (fpi_device_get_usb_device (dev),
                                self->c.interface_num, 0, &error);
  self->initialized = FALSE;
  memset (self->raw_buf, 0, sizeof (self->raw_buf));
  fpi_device_open_complete (dev, error);
}

static void
dev_close (FpDevice *dev)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  GError *error = NULL;

  if (self->enroll_tpl != NULL)
    {
      cs9711_template_free (self->enroll_tpl);
      self->enroll_tpl = NULL;
    }
  self->enroll_stage = 0;
  self->initialized = FALSE;

  g_usb_device_release_interface (fpi_device_get_usb_device (dev),
                                  self->c.interface_num, 0, &error);
  fpi_device_close_complete (dev, error);
}

static void
dev_enroll (FpDevice *dev)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  if (self->enroll_tpl != NULL)
    cs9711_template_free (self->enroll_tpl);
  self->enroll_tpl = cs9711_template_new ();
  self->enroll_stage = 0;
  start_action (dev);
}

static void
dev_verify (FpDevice *dev)
{
  start_action (dev);
}

static void
dev_identify (FpDevice *dev)
{
  start_action (dev);
}

static void
dev_cancel (FpDevice *dev)
{
  FpDeviceCs9711Tod *self = FPI_DEVICE_CS9711_TOD (dev);
  GError *error = NULL;

  send_cmd_sync (dev, self->c.cmd_reset, &error);
  g_clear_error (&error);
  fpi_device_report_finger_status_changes (dev,
                                           FP_FINGER_STATUS_NONE,
                                           FP_FINGER_STATUS_NEEDED | FP_FINGER_STATUS_PRESENT);
}

static void
fpi_device_cs9711_tod_init (FpDeviceCs9711Tod *self)
{
  self->c = cs9711_get_constants ();
  g_assert (self->c.frame_size == CS9711_FRAME_SIZE);
}

static void
fpi_device_cs9711_tod_class_init (FpDeviceCs9711TodClass *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);

  dev_class->id = "cs9711";
  dev_class->full_name = "Chipsailing CS9711Fingprint (Rust)";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->id_table = id_table;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = CS9711_NR_ENROLL_STAGES;
  dev_class->temp_hot_seconds = -1;

  dev_class->open = dev_open;
  dev_class->close = dev_close;
  dev_class->enroll = dev_enroll;
  dev_class->verify = dev_verify;
  dev_class->identify = dev_identify;
  dev_class->cancel = dev_cancel;

  fpi_device_class_auto_initialize_features (dev_class);
}

G_MODULE_EXPORT GType
fpi_tod_shared_driver_get_type (void)
{
  return fpi_device_cs9711_tod_get_type ();
}
