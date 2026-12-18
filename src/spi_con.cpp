#include "spi_con.h"

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "tmf8829_regs.h"

LOG_MODULE_REGISTER(spi_con, LOG_LEVEL_ERR);

/*
 * Every access is one chip-select cycle. On the GD32VW55x port long transfers
 * are moved by DMA (SPI TX on DMA channel 3, RX on channel 2); short register
 * accesses go through the same path and cost a few tens of microseconds.
 */
int SpiCon::transfer(size_t len, uint8_t *rx)
{
    struct spi_buf tx = {.buf = scratch_, .len = len};
    struct spi_buf_set tx_set = {.buffers = &tx, .count = 1U};
    struct spi_buf rx_bufs[2];
    struct spi_buf_set rx_set;

    /* Writes and short transfers have nothing worth receiving. */
    if ((rx == NULL) || (len <= 3U))
    {
        return spi_write_dt(bus_, &tx_set);
    }

    /* Command, address and turnaround are dropped, the rest is data. */
    rx_bufs[0].buf = discard_;
    rx_bufs[0].len = 3U;
    rx_bufs[1].buf = rx;
    rx_bufs[1].len = len - 3U;

    rx_set.buffers = rx_bufs;
    rx_set.count = 2U;

    return spi_transceive_dt(bus_, &tx_set, &rx_set);
}

int SpiCon::read_reg(uint8_t reg, uint8_t *value)
{
    scratch_[0] = TMF8829_SPI_READ;
    scratch_[1] = reg;
    scratch_[2] = 0x00U;
    scratch_[3] = 0x00U;

    return transfer(4U, value);
}

int SpiCon::write_reg(uint8_t reg, uint8_t value)
{
    scratch_[0] = TMF8829_SPI_WRITE;
    scratch_[1] = reg;
    scratch_[2] = value;

    return transfer(3U, NULL);
}

int SpiCon::read_block(uint8_t reg, uint8_t *dst, size_t len)
{
    if ((len + 3U) > scratch_size_)
    {
        LOG_ERR("Block read of %u bytes exceeds the %u byte scratch buffer", (unsigned int)len,
                (unsigned int)scratch_size_);
        return -EINVAL;
    }

    scratch_[0] = TMF8829_SPI_READ;
    scratch_[1] = reg;
    memset(&scratch_[2], 0, len + 1U);

    return transfer(len + 3U, dst);
}

int SpiCon::write_block(uint8_t reg, const uint8_t *src, size_t len)
{
    if ((len + 2U) > scratch_size_)
    {
        LOG_ERR("Block write of %u bytes exceeds the %u byte scratch buffer", (unsigned int)len,
                (unsigned int)scratch_size_);
        return -EINVAL;
    }

    scratch_[0] = TMF8829_SPI_WRITE;
    scratch_[1] = reg;
    memcpy(&scratch_[2], src, len);

    return transfer(len + 2U, NULL);
}
