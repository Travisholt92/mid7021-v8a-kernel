/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MID7021_CST226SE_H
#define MID7021_CST226SE_H

/* The stock Hynitron driver uses separate send and receive transfers.
 * The first five bytes and the extension are contiguous in points[].
 */
#define CST226SE_MAX_POINTS 5
#define CST226SE_REPORT_SIZE (5 * CST226SE_MAX_POINTS + 3)

static int cst226se_send(struct i2c_client *client, const u8 *data, int len)
{
	int ret = i2c_master_send(client, data, len);

	return ret == len ? 0 : (ret < 0 ? ret : -EIO);
}

static int cst226se_read(struct i2c_client *client, u16 reg, u8 *dst, int len)
{
	u8 cmd[] = { reg >> 8, reg & 0xff };
	int ret = cst226se_send(client, cmd, sizeof(cmd));

	if (ret)
		return ret;
	ret = i2c_master_recv(client, dst, len);
	return ret == len ? 0 : (ret < 0 ? ret : -EIO);
}

static int cst226se_identify(struct i2c_client *client)
{
	const u8 enter[] = { 0xd1, 0x01 };
	const u8 normal[] = { 0xd1, 0x0b };
	const u8 exit[] = { 0xd1, 0x09 };
	u8 buf[28];
	int ret, restore, leave, retry;

	for (retry = 0; retry < 3; retry++) {
		ret = cst226se_send(client, enter, sizeof(enter));
		if (!ret) {
			usleep_range(5000, 5500);
			ret = cst226se_read(client, 0xd1f4, buf, sizeof(buf));
		}
		restore = cst226se_send(client, normal, sizeof(normal));
		leave = cst226se_send(client, exit, sizeof(exit));
		if (!ret && !restore && !leave)
			return buf[18] == 0xa8 && !buf[19] ? 0 : -ENODEV;
		usleep_range(1000, 1500);
	}
	return ret ?: restore ?: leave;
}

static int cst226se_frame(struct i2c_client *client, u8 *points)
{
	const u8 ack[] = { 0xd0, 0x00, 0xab };
	int ret, done, count = 0, len, retry;

	for (retry = 0; retry < 2; retry++) {
		ret = cst226se_read(client, 0xd000, points, 7);
		if (!ret && points[6] == 0xab && points[0] != 0xab)
			break;
		if (!ret)
			ret = -EBADMSG;
	}
	if (!ret) {
		count = points[5] & 0x7f;
		if (count > CST226SE_MAX_POINTS) {
			ret = -EBADMSG;
		} else if (count) {
			len = (count - 1) * 5;
			if (points[5] & 0x80)
				len += 3; /* optional key trailer */
			if (len)
				ret = cst226se_read(client, 0xd007, points + 5, len);
		}
	}
	/* Release the falling-edge IRQ even on a malformed or short frame. */
	done = cst226se_send(client, ack, sizeof(ack));
	return ret ?: done ?: count;
}
#endif
