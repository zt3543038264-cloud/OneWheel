/* CPU0-only r10h acquisition. Included by imu.c, never compiled alone. */
static imu_data_t r10h_raw_body;
static uint8 r10h_sample_valid, r10h_identity_ticks;
static uint8 r10h_sat_gyro_ticks, r10h_sat_acc_ticks;
#define R10H_SAT_GYRO_LATCH_TICKS  (5u)
#define R10H_SAT_ACC_LATCH_TICKS   (50u)
static int16 r10h_signed16(const uint8 *p)
{ return (int16)((uint16)p[0] | ((uint16)p[1] << 8)); }

static uint8 r10h_read_body(void)
{
    /* IMU660RA (BMI270) burst starting at 0x0C is ACC X/Y/Z (0..2) then GYRO X/Y/Z (3..5). */
    static const char saturated_axis[6][21] = {
        "IMU SATURATED ACC X", "IMU SATURATED ACC Y", "IMU SATURATED ACC Z",
        "IMU SATURATED GYRO X", "IMU SATURATED GYRO Y", "IMU SATURATED GYRO Z"
    };
    uint8 bytes[12], j, all_ff=1, acc_zero=1, sat_gyro=0, sat_acc=0;
    const char *reason = "IMU INVALID SAMPLE";
    const char *sat_gyro_reason = 0, *sat_acc_reason = 0;
    int16 v[6];
    r10h_sample_valid=0;
    if (link_lost) return 0;
    /* BMI270 STATUS (0x03): bit7=drdy_acc, bit6=drdy_gyr. */
    if ((imu_read_reg(0x03u) & 0xC0u) != 0xC0u) { reason="IMU NOT READY"; goto invalid_sample; }
    if (!r10h_bus_read(IMU660RA_ACC_ADDRESS,bytes,sizeof(bytes))) { reason="IMU SPI READ FAIL"; goto invalid_sample; }
    for (j=0; j<12u; ++j)
    {
        if (bytes[j]!=0xFFu) all_ff=0;
        if (j<6u && bytes[j]!=0u) acc_zero=0;
    }
    if (all_ff) { reason="IMU DATA ALL FF"; goto invalid_sample; }
    if (acc_zero) { reason="IMU ACC ALL ZERO"; goto invalid_sample; }
    for (j=0; j<6u; ++j) v[j]=r10h_signed16(bytes+2u*j);
    for (j=0; j<3u; ++j)
    {
        if (v[j]>=32760 || v[j]<=-32760)
        {
            sat_acc = 1;
            if (!sat_acc_reason) sat_acc_reason = saturated_axis[j];
        }
    }
    for (j=3u; j<6u; ++j)
    {
        if (v[j]>=32760 || v[j]<=-32760)
        {
            sat_gyro = 1;
            if (!sat_gyro_reason) sat_gyro_reason = saturated_axis[j];
        }
    }
    if (sat_gyro) { if (r10h_sat_gyro_ticks < 255u) ++r10h_sat_gyro_ticks; }
    else r10h_sat_gyro_ticks = 0;
    if (sat_acc) { if (r10h_sat_acc_ticks < 255u) ++r10h_sat_acc_ticks; }
    else r10h_sat_acc_ticks = 0;
    /* Brief mechanical shocks on the accelerometer are already gated out by the
     * AHRS (> 3g). Only latch permanent saturation when a rail stays pinned. */
    if (r10h_sat_gyro_ticks >= R10H_SAT_GYRO_LATCH_TICKS ||
        r10h_sat_acc_ticks >= R10H_SAT_ACC_LATCH_TICKS)
    {
        uint8 axis;
        if (!link_lost)
        {
            for (axis=0; axis<6u; ++axis) s_saturation_raw[axis]=v[axis];
            s_saturation_valid=1;
        }
        reason = (r10h_sat_gyro_ticks >= R10H_SAT_GYRO_LATCH_TICKS) ? sat_gyro_reason : sat_acc_reason;
        goto invalid_sample;
    }
    if (++r10h_identity_ticks>=100u)
    {
        r10h_identity_ticks=0;
        if (imu_read_reg(IMU660RA_CHIP_ID)!=0x24u) { reason="IMU BAD CHIP ID"; goto invalid_sample; }
    }
    imu_sensor_to_body(imu660ra_gyro_transition(v[3]), imu660ra_gyro_transition(v[4]),
        imu660ra_gyro_transition(v[5]), &r10h_raw_body.gyro_x,&r10h_raw_body.gyro_y,&r10h_raw_body.gyro_z);
    imu_sensor_to_body(imu660ra_acc_transition(v[0]), imu660ra_acc_transition(v[1]),
        imu660ra_acc_transition(v[2]), &r10h_raw_body.acc_x,&r10h_raw_body.acc_y,&r10h_raw_body.acc_z);
    if (!isfinite(r10h_raw_body.gyro_x) || !isfinite(r10h_raw_body.gyro_y) || !isfinite(r10h_raw_body.gyro_z) ||
        !isfinite(r10h_raw_body.acc_x) || !isfinite(r10h_raw_body.acc_y) || !isfinite(r10h_raw_body.acc_z)) { reason="IMU NONFINITE"; goto invalid_sample; }
    if (link_lost) goto invalid_sample;
    r10h_sample_valid=1;
    return 1;
invalid_sample:
    imu_latch_fault(reason); /* Fixed-dt core needs explicit stopped reinit/calibration, never auto-resume. */
    return 0;
}
uint8 imu_get_raw_sample(imu_data_t *out)
{
    if (!out || !r10h_sample_valid || link_lost) return 0;
    *out=r10h_raw_body;
    return 1;
}
uint8 imu_get_startup_mean(imu_data_t *out)
{
    if (!out || calib_state!=IMU_CALIB_OK || link_lost) return 0;
    out->gyro_x=gyro_bias_x; out->gyro_y=gyro_bias_y; out->gyro_z=gyro_bias_z;
    out->acc_x=static_acc_x; out->acc_y=static_acc_y; out->acc_z=static_acc_z;
    return 1;
}
