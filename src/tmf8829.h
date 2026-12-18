/*
 * TMF8829 time of flight sensor.
 *
 * The device starts in its ROM bootloader, so init() uploads the application
 * image into RAM, starts it and applies the 48x32 configuration page. start()
 * then runs a cyclic measurement and read_depth() blocks until a complete
 * map is available.
 */

#ifndef TMF8829_H
#define TMF8829_H

#include <stddef.h>
#include <stdint.h>

#include <zephyr/drivers/spi.h>

#include "spi_con.h"
#include "tmf8829_regs.h"

/* Full 48x32 grid, used to size the caller's depth buffer. */
#define TMF8829_MAX_CELLS (TMF8829_COLS * TMF8829_ROWS)

/* Reported for a pixel without a target. */
#define TMF8829_DEPTH_INVALID 0xFFFFU

/* Largest legal frame plus pre-header, header and read preamble. */
#define TMF8829_FRAME_BUFFER_SIZE (TMF8829_FRAME_MAX + 64U)

/* Geometry and metadata of the delivered depth map. */
struct tmf8829_frame_info
{
    uint8_t cols;
    uint8_t rows;
    uint8_t fp_mode;
    uint8_t status;
};

class Tmf8829
{
  public:
    Tmf8829();

    /* Boots the sensor, uploads the application and loads the 48x32 page. */
    int init();

    /* Starts or restarts the cyclic measurement. */
    int start();

    /* Stops the cyclic measurement. */
    int stop();

    /*
     * Waits for the next measurement and expands it into a row-major map of
     * info->rows x info->cols millimetres. Missing targets are reported as
     * TMF8829_DEPTH_INVALID. The buffer holds TMF8829_MAX_CELLS entries.
     */
    int read_depth(uint16_t *depth, size_t count, int32_t timeout_ms, struct tmf8829_frame_info *info);

    /* How long the last read_depth() waited for the sensor and read the data. */
    uint32_t last_wait_ms() const
    {
        return last_wait_ms_;
    }

    uint32_t last_read_ms() const
    {
        return last_read_ms_;
    }

  private:
    /* Power-up and firmware upload. */
    int power_up();
    int bootloader_ready();
    int interface_off();
    int bootloader_command(const uint8_t *payload, size_t len);
    int download_ram();
    int download_fifo();
    int start_ram_app();
    int ensure_application();

    /* Application commands and the configuration page. */
    int app_command(uint8_t cmd, uint8_t accepted, int32_t timeout_ms);
    int load_preset(uint8_t load_cfg_cmd);
    int configure_page();
    int log_page_timing(const char *tag);
    void enable_signal_report();
    void set_confidence_threshold(uint8_t threshold);

    /* Frame transport. */
    int read_measurement(uint16_t *depth, struct tmf8829_frame_info *info);
    int wait_result(int32_t timeout_ms);
    int wait_frame(int32_t timeout_ms);
    int read_frame_header();
    int read_result_frame(size_t *frame_len);
    uint16_t frame_payload() const;
    bool frame_complete(size_t frame_len) const;
    void flush_fifo();
    void resync_fifo();

    /* Parsing. */
    void fp_geometry(uint8_t fp_mode, uint8_t *cols, uint8_t *rows_per_frame, uint8_t *frames) const;
    unsigned int pixel_size(uint8_t format) const;
    void parse_frame(uint8_t frame_index, uint8_t fp_mode, size_t frame_len, uint16_t *depth);

    /* Bus and buffers are members: no transfer allocates on the stack. */
    const struct spi_dt_spec bus_;
    uint8_t frame_[TMF8829_FRAME_BUFFER_SIZE];
    uint8_t scratch_[TMF8829_FRAME_BUFFER_SIZE + 8U];
    SpiCon spi_;
    uint8_t last_status_;
    uint32_t last_wait_ms_;
    uint32_t last_read_ms_;
    /* Time spent waiting inside read_measurement, folded into last_wait_ms_. */
    uint32_t inner_wait_ms_;
};

#endif /* TMF8829_H */
