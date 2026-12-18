/*
 * TMF8829 time of flight driver.
 *
 * Follows the ams OSRAM reference driver: select SPI, upload the application
 * image through the bootloader, start the RAM application, apply the 48x32
 * configuration page and pull result frames out of the FIFO. The INT pin is
 * not routed, so frame arrival is polled.
 */

#include "tmf8829.h"

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "tmf8829_fw.h"

LOG_MODULE_REGISTER(tmf8829, LOG_LEVEL_INF);

#define BL_TIMEOUT_MS 100
#define FW_TIMEOUT_MS 5000
#define FW_CHUNK 512U

/* Used when the preset page leaves the measurement period at zero. */
#define DEFAULT_PERIOD_MS 33U

/*
 * TMF8829_CFG_ALG_CONFIDENCE_THRESHOLD (datasheet 8.2.38) is a signal to
 * noise ratio. The reset value is 6, 4 is the legal minimum; lower values
 * report noise peaks as a permanent jitter around 200 mm.
 */
#ifndef TMF8829_CONFIDENCE_THRESHOLD
#define TMF8829_CONFIDENCE_THRESHOLD 4U
#endif

/*
 * Host side repeat of the confidence test on every peak. Peaks that only just
 * pass the chip threshold flicker between frames; they are dropped here and
 * reported as no target. Keep it at or above TMF8829_CONFIDENCE_THRESHOLD.
 */
#ifndef TMF8829_MIN_CONFIDENCE
#define TMF8829_MIN_CONFIDENCE 4U
#endif

/*
 * Requested measurement period in milliseconds. This is only a lower bound:
 * every measurement has to integrate for KILO_ITERATIONS first, and the
 * period cannot cut that short. The 48x32 preset integrates for roughly
 * 200 ms, so 33 ms changes nothing and the stream stays near 5 fps until
 * the integration time is lowered.
 *
 * The bandwidth follows from the rate that is actually reached: 3080 bytes
 * of 48x32 frame every 33 ms is 92 kB/s, so the console needs at least
 * 921600 baud. At that rate a frame occupies 33.4 ms, longer than the
 * period, which is why UART and SPI traffic run in two threads. 2 Mbit/s
 * leaves the link at about 46 %.
 */
#ifndef TMF8829_PERIOD_MS
#define TMF8829_PERIOD_MS 33U
#endif

/*
 * Integration time in kilo-iterations, 0 keeps whatever the preset loaded.
 * This, not the period, sets how long a measurement physically takes: the
 * 48x32 page integrates long enough for roughly 5 fps, and asking for a
 * shorter period only removes the pauses in between.
 */
#ifndef TMF8829_KILO_ITERATIONS
#define TMF8829_KILO_ITERATIONS 0U
#endif

/*
 * Keep the 2 byte signal strength field in every pixel. It costs 40 % more
 * FIFO traffic and this application does not forward it, so it is off by
 * default; the confidence byte that filters pixels is always present.
 */
#ifndef TMF8829_SIGNAL_REPORT
#define TMF8829_SIGNAL_REPORT 0
#endif

/* -------------------------------------------------------------------------
 * Register polling helpers
 * ---------------------------------------------------------------------- */

static int wait_reg_mask(SpiCon &spi, uint8_t reg, uint8_t mask, uint8_t expected, int32_t timeout_ms)
{
    const int64_t deadline = k_uptime_get() + timeout_ms;
    uint8_t value = 0xFFU;

    for (;;)
    {
        if ((spi.read_reg(reg, &value) == 0) && ((value & mask) == expected))
        {
            return 0;
        }

        if (k_uptime_get() > deadline)
        {
            LOG_ERR("Reg 0x%02x: expected 0x%02x in mask 0x%02x, read 0x%02x", reg, expected, mask, value);
            return -ETIMEDOUT;
        }

        k_msleep(1);
    }
}

static int wait_reg(SpiCon &spi, uint8_t reg, uint8_t expected, int32_t timeout_ms)
{
    return wait_reg_mask(spi, reg, 0xFFU, expected, timeout_ms);
}

/* -------------------------------------------------------------------------
 * Construction
 * ---------------------------------------------------------------------- */

Tmf8829::Tmf8829()
    : bus_(SPI_DT_SPEC_GET(DT_NODELABEL(tmf8829), SPI_WORD_SET(8) | SPI_TRANSFER_MSB)), frame_{}, scratch_{},
      spi_(&bus_, scratch_, sizeof(scratch_)), last_status_(0U), last_wait_ms_(0U), last_read_ms_(0U),
      inner_wait_ms_(0U)
{
}

/* -------------------------------------------------------------------------
 * Bootloader: power-up, image download and application start
 * ---------------------------------------------------------------------- */

int Tmf8829::power_up()
{
    uint8_t enable = 0;
    const int ret = spi_.read_reg(TMF8829_REG_ENABLE, &enable);

    if (ret < 0)
    {
        return ret;
    }

    /* Commands are ignored until cpu_ready, so trigger the power-up. */
    if ((enable & TMF8829_ENABLE_CPU_READY) == 0)
    {
        (void)spi_.write_reg(TMF8829_REG_ENABLE, TMF8829_ENABLE_PON);
        k_msleep(3);
    }

    return wait_reg_mask(spi_, TMF8829_REG_ENABLE, TMF8829_ENABLE_CPU_READY, TMF8829_ENABLE_CPU_READY, 2000);
}

/*
 * Turns I2C off so a floating SCL cannot disturb the bus. Not fatal: SPI keeps
 * working with both interfaces enabled and some bootloader builds answer with
 * a stale FIFO error.
 */
int Tmf8829::interface_off()
{
    uint8_t status = 0xFFU;
    const int ret = spi_.write_reg(TMF8829_REG_CMD_STAT, TMF8829_BL_CMD_I2C_OFF);

    if (ret < 0)
    {
        return ret;
    }

    k_msleep(3);

    if ((spi_.read_reg(TMF8829_REG_CMD_STAT, &status) == 0) && (status != TMF8829_BL_STAT_READY))
    {
        LOG_WRN("I2C_OFF answered 0x%02x, staying on SPI", status);
    }

    return 0;
}

int Tmf8829::bootloader_command(const uint8_t *payload, size_t len)
{
    const int ret = spi_.write_block(TMF8829_REG_CMD_STAT, payload, len);

    if (ret < 0)
    {
        return ret;
    }

    return wait_reg(spi_, TMF8829_REG_CMD_STAT, TMF8829_BL_STAT_READY, BL_TIMEOUT_MS);
}

/* Primary path: point the bootloader at the RAM start and push 128 byte chunks. */
int Tmf8829::download_ram()
{
    uint8_t cmd[2U + TMF8829_BL_MAX_PAYLOAD];
    const uint32_t address = TMF8829_FW_START;
    int ret;

    cmd[0] = TMF8829_BL_CMD_ADDR_RAM;
    cmd[1] = 4U;
    cmd[2] = (uint8_t)(address >> 0);
    cmd[3] = (uint8_t)(address >> 8);
    cmd[4] = (uint8_t)(address >> 16);
    cmd[5] = (uint8_t)(address >> 24);

    ret = bootloader_command(cmd, 6U);
    if (ret < 0)
    {
        LOG_ERR("Setting the RAM address failed: %d", ret);
        return ret;
    }

    for (uint32_t offset = 0; offset < TMF8829_FW_SIZE; offset += TMF8829_BL_MAX_PAYLOAD)
    {
        const size_t chunk = MIN(TMF8829_BL_MAX_PAYLOAD, TMF8829_FW_SIZE - offset);

        cmd[0] = TMF8829_BL_CMD_W_RAM_BOTH;
        cmd[1] = (uint8_t)chunk;
        memcpy(&cmd[2], &tmf8829_fw_image[offset], chunk);

        ret = bootloader_command(cmd, 2U + chunk);
        if (ret < 0)
        {
            LOG_ERR("RAM write at offset %u failed: %d", (unsigned int)offset, ret);
            return ret;
        }
    }

    return 0;
}

/* Fallback: stream the image through the bootloader FIFO. */
int Tmf8829::download_fifo()
{
    static uint8_t chunk_buf[FW_CHUNK];
    const uint32_t address = TMF8829_FW_START;
    uint8_t cmd[8];
    int ret;

    /*
     * The bootloader counts 32 bit words, so the announced length must cover
     * the zero padding. Announcing more than is written leaves ERR_FIFO.
     */
    const uint32_t padded = (TMF8829_FW_SIZE + 3U) & ~3U;
    const uint16_t words = (uint16_t)(padded / 4U);

    cmd[0] = TMF8829_BL_CMD_FIFO_BOTH;
    cmd[1] = 6U;
    cmd[2] = (uint8_t)(address >> 0);
    cmd[3] = (uint8_t)(address >> 8);
    cmd[4] = (uint8_t)(address >> 16);
    cmd[5] = (uint8_t)(address >> 24);
    cmd[6] = (uint8_t)(words >> 0);
    cmd[7] = (uint8_t)(words >> 8);

    ret = bootloader_command(cmd, sizeof(cmd));
    if (ret < 0)
    {
        LOG_ERR("FIFO setup rejected: %d", ret);
        return ret;
    }

    for (uint32_t offset = 0; offset < padded; offset += FW_CHUNK)
    {
        const size_t chunk = MIN(FW_CHUNK, padded - offset);

        memset(chunk_buf, 0, chunk);

        if (offset < TMF8829_FW_SIZE)
        {
            const size_t valid = MIN(chunk, TMF8829_FW_SIZE - offset);

            memcpy(chunk_buf, &tmf8829_fw_image[offset], valid);
        }

        ret = spi_.write_block(TMF8829_REG_FIFO, chunk_buf, chunk);
        if (ret < 0)
        {
            LOG_ERR("FIFO upload at offset %u failed: %d", (unsigned int)offset, ret);
            return ret;
        }

        k_msleep(1);
    }

    return wait_reg(spi_, TMF8829_REG_CMD_STAT, TMF8829_BL_STAT_READY, FW_TIMEOUT_MS);
}

int Tmf8829::start_ram_app()
{
    const uint8_t cmd = TMF8829_BL_CMD_START_RAM_APP;
    const int ret = bootloader_command(&cmd, 1U);

    if (ret < 0)
    {
        return ret;
    }

    return wait_reg(spi_, TMF8829_REG_APP_ID, TMF8829_APP_ID_APPLICATION, 500);
}

/*
 * A previous session can leave the bootloader waiting for the tail of a FIFO
 * upload: it answers ERR_FIFO and ignores every command. The missing byte
 * count is not readable, so pad with zeros until CMD_STAT is READY again,
 * then fall back to a soft reset and a cold start.
 */
int Tmf8829::bootloader_ready()
{
    static const uint8_t zeros[8] = {0};
    uint8_t stat = 0xFFU;
    uint8_t enable = 0;

    if (spi_.read_reg(TMF8829_REG_CMD_STAT, &stat) < 0)
    {
        return -EIO;
    }

    if (stat == TMF8829_BL_STAT_READY)
    {
        return 0;
    }

    LOG_WRN("Bootloader not ready, CMD_STAT 0x%02x", stat);

    if (stat == TMF8829_BL_STAT_ERR_FIFO)
    {
        for (uint32_t fed = 0; fed < (TMF8829_FW_SIZE + 256U); fed += sizeof(zeros))
        {
            (void)spi_.write_block(TMF8829_REG_FIFO, zeros, sizeof(zeros));

            if (((fed % (sizeof(zeros) * 8U)) == 0U) && (spi_.read_reg(TMF8829_REG_CMD_STAT, &stat) == 0) &&
                (stat == TMF8829_BL_STAT_READY))
            {
                LOG_INF("Finished a stranded FIFO upload after %u bytes", (unsigned int)(fed + sizeof(zeros)));
                return 0;
            }
        }
    }

    /* These status bits are write one to clear. */
    (void)spi_.write_reg(TMF8829_REG_FIFOSTATUS, 0x30U);

    /* Soft reset restarts the registers without losing the RAM. */
    (void)spi_.write_reg(TMF8829_REG_RESET, TMF8829_RESET_SOFT);
    k_msleep(50);

    if ((spi_.read_reg(TMF8829_REG_CMD_STAT, &stat) == 0) && (stat == TMF8829_BL_STAT_READY))
    {
        return 0;
    }

    /* Force the bootloader on the next power-up, then cold start it. */
    if (spi_.read_reg(TMF8829_REG_ENABLE, &enable) == 0)
    {
        enable = (uint8_t)((enable & ~TMF8829_ENABLE_POWERUP_SELECT) | TMF8829_ENABLE_POWERUP_SELECT_BOOTLOADER);
        (void)spi_.write_reg(TMF8829_REG_ENABLE, enable);
    }

    (void)spi_.write_reg(TMF8829_REG_RESET, TMF8829_RESET_HARD);
    k_msleep(100);

    if (power_up() < 0)
    {
        return -ETIMEDOUT;
    }

    k_msleep(20);

    return wait_reg(spi_, TMF8829_REG_CMD_STAT, TMF8829_BL_STAT_READY, 1000);
}

int Tmf8829::ensure_application()
{
    uint8_t app_id = 0xFFU;
    int ret = spi_.read_reg(TMF8829_REG_APP_ID, &app_id);

    if (ret < 0)
    {
        return ret;
    }

    if (app_id == TMF8829_APP_ID_APPLICATION)
    {
        return 0;
    }

    /* The image only lives in RAM, so a cold boot lands in the bootloader. */
    if (app_id != TMF8829_APP_ID_BOOTLOADER)
    {
        (void)spi_.write_reg(TMF8829_REG_RESET, TMF8829_RESET_HARD);
        k_msleep(50);

        ret = power_up();
        if (ret < 0)
        {
            return ret;
        }

        ret = spi_.read_reg(TMF8829_REG_APP_ID, &app_id);
        if (ret < 0)
        {
            return ret;
        }

        if (app_id != TMF8829_APP_ID_BOOTLOADER)
        {
            LOG_ERR("Neither application nor bootloader answered, APP_ID 0x%02x", app_id);
            return -EIO;
        }
    }

    ret = bootloader_ready();
    if (ret < 0)
    {
        return ret;
    }

    (void)interface_off();

    LOG_INF("Uploading %u bytes of application firmware", (unsigned int)TMF8829_FW_SIZE);

    ret = download_ram();
    if (ret < 0)
    {
        LOG_WRN("RAM upload failed (%d), retrying through the FIFO", ret);
        ret = download_fifo();
    }

    if (ret < 0)
    {
        return ret;
    }

    return start_ram_app();
}

/* -------------------------------------------------------------------------
 * Application commands and configuration page
 * ---------------------------------------------------------------------- */

/*
 * Sends an application command and waits until CMD_STAT stops reporting busy.
 * STAT_OK and STAT_ACCEPTED both mean the command was taken: a cyclic
 * measurement answers ACCEPTED and stays there until CMD_STOP.
 */
int Tmf8829::app_command(uint8_t cmd, uint8_t accepted, int32_t timeout_ms)
{
    const int64_t deadline = k_uptime_get() + timeout_ms;
    uint8_t stat = 0xFFU;
    const int ret = spi_.write_reg(TMF8829_REG_CMD_STAT, cmd);

    if (ret < 0)
    {
        return ret;
    }

    for (;;)
    {
        if ((spi_.read_reg(TMF8829_REG_CMD_STAT, &stat) == 0) && ((stat == TMF8829_APP_STAT_OK) || (stat == accepted)))
        {
            return 0;
        }

        if (k_uptime_get() > deadline)
        {
            LOG_ERR("Command 0x%02x left CMD_STAT at 0x%02x", cmd, stat);
            return -ETIMEDOUT;
        }

        k_msleep(1);
    }
}

/* Signal strength is the peak height, non-zero as soon as light returns. */
void Tmf8829::enable_signal_report()
{
    uint8_t format = 0;

    if (spi_.read_reg(TMF8829_CFG_RESULT_FORMAT, &format) < 0)
    {
        return;
    }

#if TMF8829_SIGNAL_REPORT
    if ((format & TMF8829_FMT_SIGNAL) == 0)
    {
        (void)spi_.write_reg(TMF8829_CFG_RESULT_FORMAT, (uint8_t)(format | TMF8829_FMT_SIGNAL));
    }
#else
    /*
     * Two bytes per pixel that this application never forwards. A 48x32
     * sub-frame shrinks from 3840 to 2304 bytes, which is 40 % less FIFO
     * traffic and parsing for the same depth map.
     */
    if ((format & TMF8829_FMT_SIGNAL) != 0)
    {
        (void)spi_.write_reg(TMF8829_CFG_RESULT_FORMAT, (uint8_t)(format & ~TMF8829_FMT_SIGNAL));
    }
#endif
}

void Tmf8829::set_confidence_threshold(uint8_t threshold)
{
    uint8_t current = 0;

    if (spi_.read_reg(TMF8829_CFG_ALG_CONFIDENCE_THRESHOLD, &current) < 0)
    {
        return;
    }

    if (current != threshold)
    {
        LOG_INF("Confidence threshold %u -> %u", (unsigned int)current, (unsigned int)threshold);
        (void)spi_.write_reg(TMF8829_CFG_ALG_CONFIDENCE_THRESHOLD, threshold);
    }
}

/* Transfers the configuration page in registers 0x20.. to the measurement unit. */
int Tmf8829::configure_page()
{
    uint16_t period = TMF8829_PERIOD_MS;

    /* A zero period stops after a single frame, so never leave it at zero. */
    if (period == 0U)
    {
        period = DEFAULT_PERIOD_MS;
    }

    /* Shows what the preset really asks for before this overrides anything. */
    (void)log_page_timing("preset");

    if (TMF8829_KILO_ITERATIONS > 0U)
    {
        (void)spi_.write_reg(TMF8829_CFG_KILO_ITERATIONS_LSB, (uint8_t)(TMF8829_KILO_ITERATIONS & 0xFFU));
        (void)spi_.write_reg(TMF8829_CFG_KILO_ITERATIONS_MSB, (uint8_t)((TMF8829_KILO_ITERATIONS >> 8) & 0xFFU));
    }

    (void)spi_.write_reg(TMF8829_CFG_PERIOD_MS_LSB, (uint8_t)(period & 0xFFU));
    (void)spi_.write_reg(TMF8829_CFG_PERIOD_MS_MSB, (uint8_t)(period >> 8));

    enable_signal_report();
    set_confidence_threshold(TMF8829_CONFIDENCE_THRESHOLD);

    (void)log_page_timing("applied");

    return app_command(TMF8829_CMD_WRITE_PAGE, TMF8829_APP_STAT_ACCEPTED, 500);
}

/*
 * Logs the timing fields of the configuration page. The period is only a
 * lower bound on the measurement cycle; the integration time is what the
 * sensor spends collecting photons and cannot be shortened by the period.
 */
int Tmf8829::log_page_timing(const char *tag)
{
    uint8_t page[TMF8829_VCSEL_PERIOD_MSB - TMF8829_CFG_PERIOD_MS_LSB + 1U];

    if (spi_.read_block(TMF8829_CFG_PERIOD_MS_LSB, page, sizeof(page)) < 0)
    {
        LOG_ERR("%s: reading the configuration page failed", tag);
        return -EIO;
    }

#define PAGE(field) ((unsigned int)page[(field) - TMF8829_CFG_PERIOD_MS_LSB])

    LOG_INF("%s: period %u ms, %u kilo-iterations, fp_mode %u, deadtime %u, vcsel %u", tag,
            PAGE(TMF8829_CFG_PERIOD_MS_LSB) | (PAGE(TMF8829_CFG_PERIOD_MS_MSB) << 8),
            PAGE(TMF8829_CFG_KILO_ITERATIONS_LSB) | (PAGE(TMF8829_CFG_KILO_ITERATIONS_MSB) << 8),
            PAGE(TMF8829_CFG_FP_MODE), PAGE(TMF8829_CFG_SPAD_DEADTIME),
            PAGE(TMF8829_VCSEL_PERIOD_LSB) | (PAGE(TMF8829_VCSEL_PERIOD_MSB) << 8));

#undef PAGE

    return 0;
}

int Tmf8829::load_preset(uint8_t load_cfg_cmd)
{
    uint8_t page = 0;
    int ret = app_command(load_cfg_cmd, TMF8829_APP_STAT_ACCEPTED, 500);

    if (ret < 0)
    {
        LOG_ERR("Loading preset 0x%02x failed: %d", load_cfg_cmd, ret);
        return ret;
    }

    if ((spi_.read_reg(TMF8829_REG_CID_RID, &page) == 0) && (page != load_cfg_cmd))
    {
        LOG_WRN("Page register reads 0x%02x, expected 0x%02x", page, load_cfg_cmd);
    }

    return configure_page();
}

/* -------------------------------------------------------------------------
 * Public control
 * ---------------------------------------------------------------------- */

int Tmf8829::init()
{
    uint8_t chip = 0;
    uint8_t enable = 0;
    int ret;

    if (!spi_.is_ready())
    {
        LOG_ERR("SPI bus not ready");
        return -ENODEV;
    }

    for (int attempt = 0; attempt < 20; attempt++)
    {
        if ((spi_.read_reg(TMF8829_REG_ID, &chip) == 0) && (chip == TMF8829_CHIP_ID))
        {
            break;
        }

        k_msleep(5);
    }

    if (chip != TMF8829_CHIP_ID)
    {
        LOG_ERR("No TMF8829 detected, chip id 0x%02x", chip);
        return -ENODEV;
    }

    ret = power_up();
    if (ret < 0)
    {
        LOG_ERR("The CPU did not report cpu_ready");
        return ret;
    }

    ret = ensure_application();
    if (ret < 0)
    {
        LOG_ERR("Firmware bring-up failed: %d", ret);
        return ret;
    }

    /* Keep starting the RAM application across later resets. */
    if (spi_.read_reg(TMF8829_REG_ENABLE, &enable) == 0)
    {
        enable = (uint8_t)((enable & ~TMF8829_ENABLE_POWERUP_SELECT) | TMF8829_ENABLE_POWERUP_SELECT_RAM);
        (void)spi_.write_reg(TMF8829_REG_ENABLE, enable);
    }

    /* Route the result event to INT_STATUS bit 0. */
    (void)spi_.write_reg(TMF8829_REG_INT_ENAB, 0x01U);

    ret = load_preset(TMF8829_CMD_LOAD_CFG_48X32);
    if (ret < 0)
    {
        LOG_ERR("Loading the 48x32 page failed: %d", ret);
        return ret;
    }

    LOG_INF("TMF8829 ready, 48x32 configuration loaded");
    return 0;
}

int Tmf8829::start()
{
    /*
     * Results left over from a previous run would be delivered as the first
     * measurement. The FIFO only drains while the measurement is stopped.
     */
    (void)stop();
    (void)spi_.write_reg(TMF8829_REG_INT_STATUS, 0x01U);
    flush_fifo();

    return app_command(TMF8829_CMD_MEASURE, TMF8829_APP_STAT_ACCEPTED, 500);
}

int Tmf8829::stop()
{
    return app_command(TMF8829_CMD_STOP, TMF8829_APP_STAT_OK, 500);
}

/* -------------------------------------------------------------------------
 * Frame transport
 * ---------------------------------------------------------------------- */

/* Reads and discards whole frames until the TX FIFO reports empty. */
void Tmf8829::flush_fifo()
{
    uint8_t fifo = 0;
    size_t len = 0;

    (void)spi_.write_reg(TMF8829_REG_FIFOSTATUS, 0x30U);

    for (int i = 0; i < 32; i++)
    {
        if ((spi_.read_reg(TMF8829_REG_FIFOSTATUS, &fifo) < 0) || ((fifo & 0x04U) != 0))
        {
            return;
        }

        if (read_result_frame(&len) < 0)
        {
            /* Stop once the FIFO is empty; a framing error is handled by the
             * caller's resync path. */
            if ((spi_.read_reg(TMF8829_REG_FIFOSTATUS, &fifo) < 0) || ((fifo & 0x04U) != 0))
            {
                return;
            }
        }
    }
}

/* Puts the FIFO back on a frame boundary, which needs a stopped measurement. */
void Tmf8829::resync_fifo()
{
    (void)stop();
    (void)spi_.write_reg(TMF8829_REG_INT_STATUS, 0x01U);
    flush_fifo();
    (void)start();
}

static int wait_result_impl(SpiCon &spi, int32_t timeout_ms)
{
    const int64_t deadline = k_uptime_get() + timeout_ms;

    for (;;)
    {
        uint8_t status = 0;
        uint8_t fifo = 0;

        if ((spi.read_reg(TMF8829_REG_INT_STATUS, &status) == 0) && ((status & 0x01U) != 0))
        {
            /* Register is write one to clear. */
            (void)spi.write_reg(TMF8829_REG_INT_STATUS, 0x01U);
            return 0;
        }

        /*
         * Fallback: a non-empty TX FIFO also means a frame is ready, in case
         * the interrupt enable was cleared when the application started.
         */
        if ((spi.read_reg(TMF8829_REG_FIFOSTATUS, &fifo) == 0) && ((fifo & 0x04U) == 0))
        {
            return 0;
        }

        if (k_uptime_get() > deadline)
        {
            return -ETIMEDOUT;
        }

        k_msleep(2);
    }
}

int Tmf8829::wait_result(int32_t timeout_ms)
{
    return wait_result_impl(spi_, timeout_ms);
}

/* wait_result() that charges the time to the sensor rather than to the read. */
int Tmf8829::wait_frame(int32_t timeout_ms)
{
    const int64_t start = k_uptime_get();
    const int ret = wait_result(timeout_ms);

    inner_wait_ms_ += (uint32_t)(k_uptime_get() - start);

    return ret;
}

/* Bytes per pixel for the configured result format. */
unsigned int Tmf8829::pixel_size(uint8_t format) const
{
    /* The reference parser maps a zero peak count to one peak. */
    unsigned int peaks = format & TMF8829_FMT_NR_PEAKS;
    unsigned int size;

    if (peaks == 0U)
    {
        peaks = 1U;
    }

    size = peaks * 3U; /* distance, snr */

    if ((format & TMF8829_FMT_SIGNAL) != 0)
    {
        size += 2U * peaks;
    }
    if ((format & TMF8829_FMT_NOISE) != 0)
    {
        size += 2U;
    }
    if ((format & TMF8829_FMT_XTALK) != 0)
    {
        size += 2U;
    }

    return size;
}

/* Reads the 5 byte pre-header and the 16 byte frame header of the next frame. */
int Tmf8829::read_frame_header()
{
    const size_t skip = TMF8829_PRE_HEADER_SIZE + TMF8829_FRAME_HEADER_SIZE;

    return spi_.read_block(TMF8829_REG_FIFOSTATUS, frame_, skip);
}

/*
 * Number of bytes that follow the 16 byte header, footer included.
 * The payload field counts from the last pre-header byte; the pre-header is
 * already included in the skip when reading the header, so only the header
 * bytes are subtracted here.
 */
uint16_t Tmf8829::frame_payload() const
{
    const uint16_t payload = (uint16_t)(frame_[7] | (frame_[8] << 8));

    if (payload < (TMF8829_FRAME_HEADER_SIZE - 4U))
    {
        return 0U;
    }

    return (uint16_t)(payload - (TMF8829_FRAME_HEADER_SIZE - 4U));
}

bool Tmf8829::frame_complete(size_t frame_len) const
{
    const size_t minimum = TMF8829_PRE_HEADER_SIZE + TMF8829_FRAME_HEADER_SIZE + TMF8829_FRAME_FOOTER_SIZE;

    if (frame_len < minimum)
    {
        LOG_WRN("Frame shorter than a header plus footer: %u", (unsigned int)frame_len);
        return false;
    }

    if ((frame_[frame_len - 2U] | (frame_[frame_len - 1U] << 8)) != TMF8829_FRAME_EOF)
    {
        LOG_WRN("Frame has no EOF marker, read %u bytes", (unsigned int)frame_len);
        return false;
    }

    return true;
}

/*
 * Reads one result frame into frame_. Frames of another type, for example the
 * 25 kB histogram dump, are consumed and skipped so the FIFO stays aligned.
 */
int Tmf8829::read_result_frame(size_t *frame_len)
{
    static uint8_t sink[256];
    const size_t skip = TMF8829_PRE_HEADER_SIZE + TMF8829_FRAME_HEADER_SIZE;
    int ret;

    for (int attempt = 0; attempt < 8; attempt++)
    {
        ret = read_frame_header();
        if (ret < 0)
        {
            return ret;
        }

        const uint16_t body = frame_payload();

        if (body == 0U)
        {
            return -EPROTO;
        }

        if ((skip + body) > sizeof(frame_))
        {
            /* Larger than any result frame: drain it in chunks. */
            uint32_t left = body;

            while (left > 0U)
            {
                const size_t want = MIN(left, sizeof(sink));

                ret = spi_.read_block(TMF8829_REG_FIFO, sink, want);
                if (ret < 0)
                {
                    return ret;
                }

                left -= want;
            }

            continue;
        }

        ret = spi_.read_block(TMF8829_REG_FIFO, &frame_[skip], body);
        if (ret < 0)
        {
            return ret;
        }

        *frame_len = skip + body;

        if ((frame_[TMF8829_PRE_HEADER_SIZE] & TMF8829_FID_MASK) == TMF8829_FID_RESULTS)
        {
            return 0;
        }
    }

    return -ENOMSG;
}

/* -------------------------------------------------------------------------
 * Parsing
 * ---------------------------------------------------------------------- */

/*
 * Grid geometry per focal plane mode. 32x32 and 48x32 interleave even rows in
 * the first frame and odd rows in the second, so a measurement has two frames.
 */
void Tmf8829::fp_geometry(uint8_t fp_mode, uint8_t *cols, uint8_t *rows_per_frame, uint8_t *frames) const
{
    switch (fp_mode)
    {
    case TMF8829_FPM_8X8A:
    case TMF8829_FPM_8X8B:
        *cols = 8U;
        *rows_per_frame = 8U;
        *frames = 1U;
        break;
    case TMF8829_FPM_16X16:
        *cols = 16U;
        *rows_per_frame = 16U;
        *frames = 1U;
        break;
    case TMF8829_FPM_32X32:
    case TMF8829_FPM_32X32S:
        *cols = 32U;
        *rows_per_frame = 16U;
        *frames = 2U;
        break;
    case TMF8829_FPM_48X32:
    default:
        *cols = 48U;
        *rows_per_frame = 16U;
        *frames = 2U;
        break;
    }
}

void Tmf8829::parse_frame(uint8_t frame_index, uint8_t fp_mode, size_t frame_len, uint16_t *depth)
{
    const size_t skip = TMF8829_PRE_HEADER_SIZE + TMF8829_FRAME_HEADER_SIZE;
    const uint8_t format = frame_[TMF8829_PRE_HEADER_SIZE + 1];
    const unsigned int size = pixel_size(format);
    uint8_t cols = 0;
    uint8_t rows = 0;
    uint8_t frames = 1U;

    fp_geometry(fp_mode, &cols, &rows, &frames);

    if ((size == 0U) || (frame_len < (skip + TMF8829_FRAME_FOOTER_SIZE)))
    {
        return;
    }

    const uint8_t *pixel = &frame_[skip];

    for (unsigned int row = 0; row < rows; row++)
    {
        const unsigned int out_row = (frames == 1U) ? row : ((row * 2U) + frame_index);
        uint16_t *out = &depth[out_row * cols];

        for (unsigned int col = 0; col < cols; col++)
        {
            const uint8_t *p = pixel + (((row * cols) + col) * size);
            uint16_t raw;

            /* Noise and crosstalk, when present, precede the peak list. */
            if ((format & TMF8829_FMT_NOISE) != 0)
            {
                p += 2;
            }
            if ((format & TMF8829_FMT_XTALK) != 0)
            {
                p += 2;
            }

            raw = (uint16_t)(p[0] | (p[1] << 8));

            /*
             * Zero means no target. The third byte is the peak confidence;
             * peaks that only just pass the chip threshold flicker in and out
             * between frames, so the host repeats the test.
             */
            if ((raw == 0U) || (p[2] < TMF8829_MIN_CONFIDENCE))
            {
                out[col] = (uint16_t)TMF8829_DEPTH_INVALID;
            }
            else
            {
                out[col] = (uint16_t)(raw / TMF8829_DISTANCE_DIV);
            }
        }
    }
}

/* -------------------------------------------------------------------------
 * Frame read-out
 * ---------------------------------------------------------------------- */

int Tmf8829::read_depth(uint16_t *depth, size_t count, int32_t timeout_ms, struct tmf8829_frame_info *info)
{
    if ((depth == NULL) || (info == NULL) || (count < TMF8829_MAX_CELLS))
    {
        return -EINVAL;
    }

    const int64_t start = k_uptime_get();

    inner_wait_ms_ = 0U;

    const int ret = wait_result(timeout_ms);
    const uint32_t waited = (uint32_t)(k_uptime_get() - start);

    if (ret < 0)
    {
        last_wait_ms_ = waited;
        last_read_ms_ = 0U;
        return ret;
    }

    const int read_ret = read_measurement(depth, info);
    const uint32_t elapsed = (uint32_t)(k_uptime_get() - start);

    /*
     * A 48x32 measurement publishes two sub-frames about one integration
     * apart. That gap is sensor time, not transfer time, so it belongs in
     * the wait figure; otherwise it looks like the SPI read is the problem.
     */
    last_wait_ms_ = waited + inner_wait_ms_;
    last_read_ms_ = (elapsed > last_wait_ms_) ? (elapsed - last_wait_ms_) : 0U;

    return read_ret;
}

/* Consumes the frames of one measurement and fills the depth map. */
int Tmf8829::read_measurement(uint16_t *depth, struct tmf8829_frame_info *info)
{
    uint8_t cols = 0;
    uint8_t rows_per_frame = 0;
    uint8_t frames = 0;
    uint8_t fp_mode = TMF8829_FPM_48X32;
    size_t len = 0;
    int ret;

    for (uint8_t frame = 0;; frame++)
    {
        /*
         * Every frame has to be consumed, including the second interlaced
         * half: leaving it in the FIFO desynchronises all later reads.
         */
        for (int attempt = 0; attempt < 3; attempt++)
        {
            ret = read_result_frame(&len);
            if (ret != -ENOMSG)
            {
                break;
            }

            if (wait_frame(300) < 0)
            {
                break;
            }
        }

        if (ret < 0)
        {
            if ((ret == -EPROTO) || (ret == -EMSGSIZE))
            {
                resync_fifo();
            }

            return ret;
        }

        if (!frame_complete(len))
        {
            return -EPROTO;
        }

        if (frame == 0U)
        {
            /* The geometry is only known once the first header is in. */
            fp_mode = frame_[TMF8829_PRE_HEADER_SIZE] & TMF8829_FPM_MASK;
            fp_geometry(fp_mode, &cols, &rows_per_frame, &frames);
        }

        last_status_ = frame_[len - TMF8829_FRAME_FOOTER_SIZE + 8];
        parse_frame(frame, fp_mode, len, depth);

        if ((unsigned int)(frame + 1U) >= frames)
        {
            break;
        }

        /* The second half of an interlaced measurement has its own event. */
        if (wait_frame(300) < 0)
        {
            return -ETIMEDOUT;
        }
    }

    info->cols = cols;
    info->rows = (uint8_t)(rows_per_frame * frames);
    info->fp_mode = fp_mode;
    info->status = last_status_;

    return 0;
}
