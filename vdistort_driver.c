// SPDX-License-Identifier: GPL-2.0
/*
 * vdistort_driver.c — виртуальный V4L2-драйвер с эффектами "волна" и "тоннель"
 * Astra Linux 1.7, ядро 5.15
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/videodev2.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>
#include <linux/fixp-arith.h>
#include <linux/spinlock.h>
#include <linux/mutex.h>

#define VDISTORT_WIDTH   640
#define VDISTORT_HEIGHT  480
#define VDISTORT_FPS     25
#define VDISTORT_SIZE    (VDISTORT_WIDTH * VDISTORT_HEIGHT * 2)

enum vdistort_mode {
    VDISTORT_MODE_WAVE = 0,
    VDISTORT_MODE_TUNNEL = 1,
};

struct vdistort_params {
    enum vdistort_mode mode;
    int amplitude;
    int period;
    int tunnel_k;
};

struct vdistort_buf {
    struct vb2_v4l2_buffer vb;
    struct list_head list;
};

struct vdistort_dev {
    struct v4l2_device v4l2_dev;
    struct video_device vdev;
    struct vb2_queue queue;
    struct v4l2_ctrl_handler ctrl_handler;
    struct vdistort_params params;

    struct mutex lock;

    struct list_head free_bufs;
    spinlock_t slock;

    struct timer_list timer;
    bool streaming;

    u8 *src_frame;
    int *map_x;
    int *map_y;
    bool map_valid;
    int *sin_table;
};

static struct vdistort_dev *vdistort_dev_ptr;

/* Тестовый паттерн: четыре квадранта с градиентом и сеткой каждые 32 пикселя */
static void generate_test_pattern(u8 *buf, int w, int h)
{
    int x, y;
    u8 *p = buf;

    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x += 2) {
            u8 y0, y1, cb, cr;

            y0 = (u8)(((x + y) * 255) / (w + h));
            y1 = (u8)((((x + 1) + y) * 255) / (w + h));

            if (x < w / 2 && y < h / 2) {
                cb = 128; cr = 128;
            } else if (x >= w / 2 && y < h / 2) {
                cb = 200; cr = 100;
            } else if (x < w / 2 && y >= h / 2) {
                cb = 100; cr = 200;
            } else {
                cb = 150; cr = 150;
            }

            if ((x % 32 == 0) || (y % 32 == 0)) {
                y0 = 255;
                y1 = 255;
                cb = 128;
                cr = 128;
            }

            *p++ = y0;
            *p++ = cb;
            *p++ = y1;
            *p++ = cr;
        }
    }
}

/* Таблица синусов: считаем один раз, в кадре только индексация */
static void build_sin_table(struct vdistort_dev *dev)
{
    int y;
    int A = dev->params.amplitude;
    int T = dev->params.period;

    if (!dev->sin_table)
        return;

    for (y = 0; y < VDISTORT_HEIGHT; y++) {
        int deg = (360 * y) / T;
        s32 s = fixp_sin32(deg);
        dev->sin_table[y] = (int)(((s64)A * s) / 0x7fffffff);
    }
}

/* Волна: сдвиг строки кратен 4 байтам, чтобы не разорвать пары Y0 Cb Y1 Cr */
static void apply_wave(struct vdistort_dev *dev, const u8 *src, u8 *dst)
{
    int y, x_byte;
    int w = VDISTORT_WIDTH;
    int h = VDISTORT_HEIGHT;

    for (y = 0; y < h; y++) {
        int shift = dev->sin_table[y];
        int byte_shift = (shift / 2) * 4;

        for (x_byte = 0; x_byte < w * 2; x_byte += 4) {
            int src_byte = x_byte + byte_shift;

            if (src_byte < 0)
                src_byte = 0;
            if (src_byte >= w * 2)
                src_byte = w * 2 - 4;

            dst[y * w * 2 + x_byte + 0] = src[y * w * 2 + src_byte + 0];
            dst[y * w * 2 + x_byte + 1] = src[y * w * 2 + src_byte + 1];
            dst[y * w * 2 + x_byte + 2] = src[y * w * 2 + src_byte + 2];
            dst[y * w * 2 + x_byte + 3] = src[y * w * 2 + src_byte + 3];
        }
    }
}

/* Билинейная интерполяция только для яркости */
static u8 bilinear_y(const u8 *src, int w, int h, int x, int y)
{
    int x0 = x >> 8;
    int y0 = y >> 8;
    int fx = x & 0xff;
    int fy = y & 0xff;
    int x1 = x0 + 1;
    int y1 = y0 + 1;

    u8 y00, y10, y01, y11;
    int val;

    if (x0 < 0) x0 = 0;
    if (x1 >= w) x1 = w - 1;
    if (y0 < 0) y0 = 0;
    if (y1 >= h) y1 = h - 1;

    y00 = src[y0 * w * 2 + x0 * 2];
    y10 = src[y0 * w * 2 + x1 * 2];
    y01 = src[y1 * w * 2 + x0 * 2];
    y11 = src[y1 * w * 2 + x1 * 2];

    val = (256 - fx) * (256 - fy) * y00
        + fx * (256 - fy) * y10
        + (256 - fx) * fy * y01
        + fx * fy * y11;
    val >>= 16;

    return (u8)val;
}

/* Тоннель: r_in = K / r, cos ≈ dx/r, sin ≈ dy/r */
static void apply_tunnel(struct vdistort_dev *dev, const u8 *src, u8 *dst)
{
    int x, y;
    int w = VDISTORT_WIDTH;
    int h = VDISTORT_HEIGHT;
    int cx = w / 2;
    int cy = h / 2;
    int K = dev->params.tunnel_k;

    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            int dx = x - cx;
            int dy = y - cy;
            int r2 = dx * dx + dy * dy;
            int r;
            int x_in_fp, y_in_fp;
            int x_in, y_in;
            u8 y_val;

            if (r2 < 1)
                r2 = 1;

            r = int_sqrt(r2);
            if (r < 1)
                r = 1;

            {
                int r_in_fp = (K << 8) / r;

                x_in_fp = (cx << 8) + (dx * r_in_fp) / r;
                y_in_fp = (cy << 8) + (dy * r_in_fp) / r;

                x_in = x_in_fp >> 8;
                y_in = y_in_fp >> 8;

                if (x_in < 0) x_in = 0;
                if (x_in >= w) x_in = w - 1;
                if (y_in < 0) y_in = 0;
                if (y_in >= h) y_in = h - 1;

                y_val = bilinear_y(src, w, h, x_in_fp, y_in_fp);

                {
                    int pair_x = (x_in / 2) * 2;
                    int src_idx = y_in * w * 2 + pair_x * 2;
                    int dst_idx = y * w * 2 + (x / 2) * 4;

                    dst[dst_idx + 0] = y_val;
                    dst[dst_idx + 1] = src[src_idx + 1];
                    dst[dst_idx + 2] = src[src_idx + 2];
                    dst[dst_idx + 3] = src[src_idx + 3];
                }
            }
        }
    }
}

/* Нулевые параметры — просто копия кадра */
static void apply_distortion(struct vdistort_dev *dev, const u8 *src, u8 *dst)
{
    if (dev->params.mode == VDISTORT_MODE_WAVE) {
        if (dev->params.amplitude == 0) {
            memcpy(dst, src, VDISTORT_SIZE);
        } else {
            build_sin_table(dev);
            apply_wave(dev, src, dst);
        }
    } else {
        if (dev->params.tunnel_k == 0) {
            memcpy(dst, src, VDISTORT_SIZE);
        } else {
            apply_tunnel(dev, src, dst);
        }
    }
}

static int vdistort_queue_setup(struct vb2_queue *q,
                                unsigned int *num_buffers,
                                unsigned int *num_planes,
                                unsigned int sizes[],
                                struct device *alloc_devs[])
{
    if (*num_planes) {
        if (sizes[0] < VDISTORT_SIZE)
            return -EINVAL;
        return 0;
    }

    *num_planes = 1;
    sizes[0] = VDISTORT_SIZE;
    if (*num_buffers < 3)
        *num_buffers = 3;

    return 0;
}

static int vdistort_buf_prepare(struct vb2_buffer *vb)
{
    if (vb2_plane_size(vb, 0) < VDISTORT_SIZE)
        return -EINVAL;
    return 0;
}

static void vdistort_buf_queue(struct vb2_buffer *vb)
{
    struct vdistort_dev *dev = vb2_get_drv_priv(vb->vb2_queue);
    struct vdistort_buf *buf = container_of(vb, struct vdistort_buf, vb.vb2_buf);
    unsigned long flags;

    spin_lock_irqsave(&dev->slock, flags);
    list_add_tail(&buf->list, &dev->free_bufs);
    spin_unlock_irqrestore(&dev->slock, flags);
}

static int vdistort_start_streaming(struct vb2_queue *q, unsigned int count)
{
    struct vdistort_dev *dev = vb2_get_drv_priv(q);

    dev->streaming = true;
    mod_timer(&dev->timer, jiffies + msecs_to_jiffies(1000 / VDISTORT_FPS));

    return 0;
}

static void vdistort_stop_streaming(struct vb2_queue *q)
{
    struct vdistort_dev *dev = vb2_get_drv_priv(q);
    struct vdistort_buf *buf, *tmp;
    unsigned long flags;

    dev->streaming = false;
    del_timer_sync(&dev->timer);

    spin_lock_irqsave(&dev->slock, flags);
    list_for_each_entry_safe(buf, tmp, &dev->free_bufs, list) {
        list_del(&buf->list);
        vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
    }
    spin_unlock_irqrestore(&dev->slock, flags);
}

static const struct vb2_ops vdistort_vb2_ops = {
    .queue_setup = vdistort_queue_setup,
    .buf_prepare = vdistort_buf_prepare,
    .buf_queue = vdistort_buf_queue,
    .start_streaming = vdistort_start_streaming,
    .stop_streaming = vdistort_stop_streaming,
};

static void vdistort_timer_callback(struct timer_list *t)
{
    struct vdistort_dev *dev = from_timer(dev, t, timer);
    struct vdistort_buf *buf;
    unsigned long flags;
    void *dst;

    if (!dev->streaming)
        return;

    spin_lock_irqsave(&dev->slock, flags);
    if (list_empty(&dev->free_bufs)) {
        spin_unlock_irqrestore(&dev->slock, flags);
        goto rearm;
    }
    buf = list_first_entry(&dev->free_bufs, struct vdistort_buf, list);
    list_del(&buf->list);
    spin_unlock_irqrestore(&dev->slock, flags);

    dst = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);
    if (dst) {
        apply_distortion(dev, dev->src_frame, dst);
        vb2_set_plane_payload(&buf->vb.vb2_buf, 0, VDISTORT_SIZE);
    }

    vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);

rearm:
    mod_timer(&dev->timer, jiffies + msecs_to_jiffies(1000 / VDISTORT_FPS));
}

static int vdistort_s_ctrl(struct v4l2_ctrl *ctrl)
{
    struct vdistort_dev *dev = container_of(ctrl->handler,
                                             struct vdistort_dev, ctrl_handler);

    switch (ctrl->id) {
    case V4L2_CID_USER_CLASS + 0x1000:
        dev->params.mode = ctrl->val;
        dev->map_valid = false;
        break;
    case V4L2_CID_USER_CLASS + 0x1001:
        dev->params.amplitude = ctrl->val;
        dev->map_valid = false;
        break;
    case V4L2_CID_USER_CLASS + 0x1002:
        dev->params.period = ctrl->val;
        dev->map_valid = false;
        break;
    case V4L2_CID_USER_CLASS + 0x1003:
        dev->params.tunnel_k = ctrl->val;
        dev->map_valid = false;
        break;
    }
    return 0;
}

static const struct v4l2_ctrl_ops vdistort_ctrl_ops = {
    .s_ctrl = vdistort_s_ctrl,
};

static const struct v4l2_ctrl_config vdistort_ctrl_mode = {
    .ops = &vdistort_ctrl_ops,
    .id = V4L2_CID_USER_CLASS + 0x1000,
    .name = "Effect Mode",
    .type = V4L2_CTRL_TYPE_INTEGER,
    .min = 0, .max = 1, .step = 1, .def = 0,
};

static const struct v4l2_ctrl_config vdistort_ctrl_amplitude = {
    .ops = &vdistort_ctrl_ops,
    .id = V4L2_CID_USER_CLASS + 0x1001,
    .name = "Amplitude",
    .type = V4L2_CTRL_TYPE_INTEGER,
    .min = 0, .max = 100, .step = 1, .def = 20,
};

static const struct v4l2_ctrl_config vdistort_ctrl_period = {
    .ops = &vdistort_ctrl_ops,
    .id = V4L2_CID_USER_CLASS + 0x1002,
    .name = "Period",
    .type = V4L2_CTRL_TYPE_INTEGER,
    .min = 10, .max = 200, .step = 1, .def = 100,
};

static const struct v4l2_ctrl_config vdistort_ctrl_tunnel_k = {
    .ops = &vdistort_ctrl_ops,
    .id = V4L2_CID_USER_CLASS + 0x1003,
    .name = "Tunnel K",
    .type = V4L2_CTRL_TYPE_INTEGER,
    .min = 100, .max = 4000, .step = 1, .def = 2000,
};

static int vdistort_querycap(struct file *file, void *priv,
                             struct v4l2_capability *cap)
{
    strscpy(cap->driver, "vdistort_driver", sizeof(cap->driver));
    strscpy(cap->card, "Virtual Distortion Camera", sizeof(cap->card));
    strscpy(cap->bus_info, "platform:vdistort", sizeof(cap->bus_info));
    cap->capabilities = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
                        V4L2_CAP_DEVICE_CAPS;
    cap->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
    return 0;
}

static int vdistort_enum_fmt(struct file *file, void *priv,
                             struct v4l2_fmtdesc *f)
{
    if (f->index > 0)
        return -EINVAL;
    f->pixelformat = V4L2_PIX_FMT_YUYV;
    strscpy(f->description, "YUYV 4:2:2", sizeof(f->description));
    return 0;
}

static int vdistort_g_fmt(struct file *file, void *priv,
                          struct v4l2_format *f)
{
    f->fmt.pix.width = VDISTORT_WIDTH;
    f->fmt.pix.height = VDISTORT_HEIGHT;
    f->fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    f->fmt.pix.field = V4L2_FIELD_NONE;
    f->fmt.pix.colorspace = V4L2_COLORSPACE_SMPTE170M;
    f->fmt.pix.ycbcr_enc = V4L2_YCBCR_ENC_601;
    f->fmt.pix.quantization = V4L2_QUANTIZATION_LIM_RANGE;
    f->fmt.pix.bytesperline = VDISTORT_WIDTH * 2;
    f->fmt.pix.sizeimage = VDISTORT_SIZE;
    return 0;
}

static int vdistort_s_fmt(struct file *file, void *priv,
                          struct v4l2_format *f)
{
    return vdistort_g_fmt(file, priv, f);
}

static int vdistort_try_fmt(struct file *file, void *priv,
                            struct v4l2_format *f)
{
    return vdistort_g_fmt(file, priv, f);
}

static int vdistort_g_input(struct file *file, void *priv, unsigned int *i)
{
    *i = 0;
    return 0;
}

static int vdistort_enum_input(struct file *file, void *priv,
                               struct v4l2_input *inp)
{
    if (inp->index > 0)
        return -EINVAL;
    strscpy(inp->name, "Camera", sizeof(inp->name));
    inp->type = V4L2_INPUT_TYPE_CAMERA;
    inp->std = V4L2_STD_UNKNOWN;
    return 0;
}

static int vdistort_s_input(struct file *file, void *priv, unsigned int i)
{
    if (i > 0)
        return -EINVAL;
    return 0;
}

/* Обнуляем reserved перед вызовом vb2_ioctl_reqbufs — этого требует старая версия v4l2-compliance */
static int vdistort_reqbufs(struct file *file, void *priv,
                            struct v4l2_requestbuffers *req)
{
    memset(req->reserved, 0, sizeof(req->reserved));
    return vb2_ioctl_reqbufs(file, priv, req);
}

static const struct v4l2_ioctl_ops vdistort_ioctl_ops = {
    .vidioc_querycap = vdistort_querycap,
    .vidioc_enum_fmt_vid_cap = vdistort_enum_fmt,
    .vidioc_g_fmt_vid_cap = vdistort_g_fmt,
    .vidioc_s_fmt_vid_cap = vdistort_s_fmt,
    .vidioc_try_fmt_vid_cap = vdistort_try_fmt,
    .vidioc_g_input = vdistort_g_input,
    .vidioc_enum_input = vdistort_enum_input,
    .vidioc_s_input = vdistort_s_input,
    .vidioc_reqbufs = vdistort_reqbufs,
    .vidioc_querybuf = vb2_ioctl_querybuf,
    .vidioc_qbuf = vb2_ioctl_qbuf,
    .vidioc_dqbuf = vb2_ioctl_dqbuf,
    .vidioc_streamon = vb2_ioctl_streamon,
    .vidioc_streamoff = vb2_ioctl_streamoff,
    .vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
    .vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations vdistort_fops = {
    .owner = THIS_MODULE,
    .open = v4l2_fh_open,
    .release = vb2_fop_release,
    .poll = vb2_fop_poll,
    .mmap = vb2_fop_mmap,
    .unlocked_ioctl = video_ioctl2,
};

static int vdistort_init_device(struct vdistort_dev *dev)
{
    int ret;

    strscpy(dev->v4l2_dev.name, "vdistort", sizeof(dev->v4l2_dev.name));
    ret = v4l2_device_register(NULL, &dev->v4l2_dev);
    if (ret)
        return ret;

    dev->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    dev->queue.io_modes = VB2_MMAP;
    dev->queue.drv_priv = dev;
    dev->queue.buf_struct_size = sizeof(struct vdistort_buf);
    dev->queue.ops = &vdistort_vb2_ops;
    dev->queue.mem_ops = &vb2_vmalloc_memops;
    dev->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
    dev->queue.lock = &dev->lock;
    ret = vb2_queue_init(&dev->queue);
    if (ret)
        goto err_v4l2;

    dev->vdev.v4l2_dev = &dev->v4l2_dev;
    dev->vdev.fops = &vdistort_fops;
    dev->vdev.ioctl_ops = &vdistort_ioctl_ops;
    dev->vdev.queue = &dev->queue;
    dev->vdev.release = video_device_release_empty;
    dev->vdev.lock = &dev->lock;
    strscpy(dev->vdev.name, "vdistort", sizeof(dev->vdev.name));
    dev->vdev.vfl_dir = VFL_DIR_RX;
    dev->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;

    v4l2_ctrl_handler_init(&dev->ctrl_handler, 4);
    v4l2_ctrl_new_custom(&dev->ctrl_handler, &vdistort_ctrl_mode, NULL);
    v4l2_ctrl_new_custom(&dev->ctrl_handler, &vdistort_ctrl_amplitude, NULL);
    v4l2_ctrl_new_custom(&dev->ctrl_handler, &vdistort_ctrl_period, NULL);
    v4l2_ctrl_new_custom(&dev->ctrl_handler, &vdistort_ctrl_tunnel_k, NULL);

    if (dev->ctrl_handler.error) {
        ret = dev->ctrl_handler.error;
        goto err_queue;
    }
    dev->vdev.ctrl_handler = &dev->ctrl_handler;
    v4l2_ctrl_handler_setup(&dev->ctrl_handler);

    ret = video_register_device(&dev->vdev, VFL_TYPE_VIDEO, -1);
    if (ret)
        goto err_ctrl;

    return 0;

err_ctrl:
    v4l2_ctrl_handler_free(&dev->ctrl_handler);
err_queue:
    vb2_queue_release(&dev->queue);
err_v4l2:
    v4l2_device_unregister(&dev->v4l2_dev);
    return ret;
}

static void vdistort_release_device(struct vdistort_dev *dev)
{
    video_unregister_device(&dev->vdev);
    v4l2_ctrl_handler_free(&dev->ctrl_handler);
    vb2_queue_release(&dev->queue);
    v4l2_device_unregister(&dev->v4l2_dev);
}

static int __init vdistort_init(void)
{
    struct vdistort_dev *dev;
    int ret;

    dev = kzalloc(sizeof(*dev), GFP_KERNEL);
    if (!dev)
        return -ENOMEM;

    dev->src_frame = kmalloc(VDISTORT_SIZE, GFP_KERNEL);
    if (!dev->src_frame) {
        kfree(dev);
        return -ENOMEM;
    }
    generate_test_pattern(dev->src_frame, VDISTORT_WIDTH, VDISTORT_HEIGHT);

    dev->sin_table = kmalloc_array(VDISTORT_HEIGHT, sizeof(int), GFP_KERNEL);
    if (!dev->sin_table) {
        kfree(dev->src_frame);
        kfree(dev);
        return -ENOMEM;
    }

    dev->map_x = kmalloc_array(VDISTORT_WIDTH * VDISTORT_HEIGHT,
                               sizeof(int), GFP_KERNEL);
    dev->map_y = kmalloc_array(VDISTORT_WIDTH * VDISTORT_HEIGHT,
                               sizeof(int), GFP_KERNEL);
    if (!dev->map_x || !dev->map_y) {
        kfree(dev->map_x);
        kfree(dev->map_y);
        kfree(dev->sin_table);
        kfree(dev->src_frame);
        kfree(dev);
        return -ENOMEM;
    }
    dev->map_valid = false;

    mutex_init(&dev->lock);
    spin_lock_init(&dev->slock);
    INIT_LIST_HEAD(&dev->free_bufs);
    timer_setup(&dev->timer, vdistort_timer_callback, 0);

    dev->params.mode = VDISTORT_MODE_WAVE;
    dev->params.amplitude = 20;
    dev->params.period = 100;
    dev->params.tunnel_k = 2000;

    ret = vdistort_init_device(dev);
    if (ret) {
        kfree(dev->map_x);
        kfree(dev->map_y);
        kfree(dev->sin_table);
        kfree(dev->src_frame);
        kfree(dev);
        return ret;
    }

    vdistort_dev_ptr = dev;
    pr_info("vdistort_driver: loaded, /dev/video%d\n", dev->vdev.num);
    return 0;
}

static void __exit vdistort_exit(void)
{
    struct vdistort_dev *dev = vdistort_dev_ptr;

    if (!dev)
        return;

    del_timer_sync(&dev->timer);
    vdistort_release_device(dev);
    kfree(dev->map_x);
    kfree(dev->map_y);
    kfree(dev->sin_table);
    kfree(dev->src_frame);
    kfree(dev);
    pr_info("vdistort_driver: unloaded\n");
}

module_init(vdistort_init);
module_exit(vdistort_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Курсовой проект");
MODULE_DESCRIPTION("Виртуальный V4L2-драйвер с пространственными искажениями");
