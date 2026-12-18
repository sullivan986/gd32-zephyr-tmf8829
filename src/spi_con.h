/*
 * Synchronous SPI transport for the TMF8829.
 *
 * Every access is one chip-select cycle built in a caller supplied scratch
 * buffer: <command><register>[data...]. A read inserts a turnaround byte, so
 * the received byte stream starts three bytes late.
 *
 * Only one thread may use an instance; the TMF8829 driver calls it from the
 * thread that owns the sensor.
 */

#ifndef SPI_CON_H
#define SPI_CON_H

#include <stddef.h>
#include <stdint.h>

#include <zephyr/drivers/spi.h>

class SpiCon
{
  public:
    /* scratch must hold the largest read plus three bytes of framing. */
    SpiCon(const struct spi_dt_spec *bus, uint8_t *scratch, size_t scratch_size)
        : bus_(bus), scratch_(scratch), scratch_size_(scratch_size), discard_{}
    {
    }

    bool is_ready() const
    {
        return spi_is_ready_dt(bus_);
    }

    int read_reg(uint8_t reg, uint8_t *value);
    int write_reg(uint8_t reg, uint8_t value);
    int read_block(uint8_t reg, uint8_t *dst, size_t len);
    int write_block(uint8_t reg, const uint8_t *src, size_t len);

  private:
    /*
     * Clocks out the first len bytes of the scratch buffer. When rx is not
     * null, the bytes behind command, address and turnaround are copied there.
     */
    int transfer(size_t len, uint8_t *rx);

    const struct spi_dt_spec *bus_;
    uint8_t *scratch_;
    size_t scratch_size_;
    uint8_t discard_[3];
};

#endif /* SPI_CON_H */
