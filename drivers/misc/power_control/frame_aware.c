/* SPDX-License-Identifier: GPL-2.0 */
/*
 * frame_aware_unfair.c
 * Event Driven Low Power Edition (Dynamic Big Core Frequency, Cold Start Boost)
 *
 * - stop periodic polling on screen-off
 * - ignore input events when screen-off
 * - use delayed_work for idle detection (no frequent wakeups)
 * - on screen-off: restrict all tasks to little cores and try to offline big cores
 * - on screen-on: foreground tasks run on all cores, busy background tasks run on all cores
 * - big core frequency dynamic: ACTIVE_FREQ_KHZ on touch or cold start, 700MHz after 15s idle
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/sched/signal.h>
#include <linux/sched.h>
#include <linux/mutex.h>
#include <linux/input.h>
#include <linux/fb.h>
#include <linux/notifier.h>
#include <linux/cpumask.h>
#include <linux/cpufreq.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/cpu.h>
#include <linux/delay.h>
#include <linux/device.h>

extern int pc_set_persistent_limit(unsigned int khz);

/* --- tune these for your platform --- */
#define LOCK_FREQ_KHZ        300000
#define ACTIVE_FREQ_KHZ     1700000
#define IDLE_FORCE_FREQ_KHZ  300000
#define BIG_CORE_IDLE_FREQ_KHZ 700000
#define BIG_CORE_MID_FREQ_KHZ 1200000

#define LITTLE_START 0
#define LITTLE_END   3
#define BIG_START    4
#define BIG_END      7

#define TASK_BUSY_THRESHOLD   65
#define IDLE_TRIGGER_MS       3000
#define TOUCH_IDLE_MS        15000
#define COLD_START_BOOST_MS   0

/* cpumask sets */
static cpumask_t little_mask;
static cpumask_t big_mask;
static cpumask_t all_mask;

/* state */
static pid_t fg_pid;
static bool screen_on = true;
static DEFINE_MUTEX(fg_lock);
static unsigned long last_touch_jiffies;
static struct kobject *fa_kobj;

/* snapshot for per-task delta calculation */
struct fa_task_snapshot {
    unsigned long prev_utime;
    unsigned long prev_stime;
    unsigned long prev_jiffies;
};
static struct fa_task_snapshot fg_snap;

/* delayed work for idle detection */
static struct delayed_work idle_dwork;

/* delayed work for cold start boost */
static struct delayed_work cold_start_dwork;

/* init cpu masks */
static void init_masks(void)
{
    int i;
    cpumask_clear(&little_mask);
    for (i = LITTLE_START; i <= LITTLE_END; i++)
        if (cpu_possible(i))
            cpumask_set_cpu(i, &little_mask);

    cpumask_clear(&big_mask);
    for (i = BIG_START; i <= BIG_END; i++)
        if (cpu_possible(i))
            cpumask_set_cpu(i, &big_mask);

    cpumask_copy(&all_mask, cpu_possible_mask);
}

/* per-task load percent */
static unsigned int task_load_percent(struct task_struct *t)
{
    unsigned long utime, stime, delta_utime, delta_stime, delta_j;
    unsigned int percent = 0;
    unsigned long now_j = jiffies;

    if (!t || !t->mm)
        return 0;

    rcu_read_lock();
    utime = t->utime;
    stime = t->stime;
    rcu_read_unlock();

    delta_utime = utime - fg_snap.prev_utime;
    delta_stime = stime - fg_snap.prev_stime;
    delta_j = now_j - fg_snap.prev_jiffies;
    if (delta_j == 0) delta_j = 1;

    percent = ((delta_utime + delta_stime) * 100) / delta_j;
    if (percent > 100) percent = 100;

    fg_snap.prev_utime = utime;
    fg_snap.prev_stime = stime;
    fg_snap.prev_jiffies = now_j;

    return percent;
}

/* promote foreground and busy background tasks */
static void promote_fg_if_busy(void)
{
    struct task_struct *p;
    struct task_struct *fg_task = NULL;

    rcu_read_lock();
    if (fg_pid)
        fg_task = find_task_by_vpid(fg_pid);

    for_each_process(p) {
        if (!p->mm)
            continue;

        if (fg_task && p->pid == fg_pid) {
            set_user_nice(p, -10);
            if (screen_on)
                set_cpus_allowed_ptr(p, &all_mask);
            else
                set_cpus_allowed_ptr(p, &little_mask);
        } else {
            unsigned int load = task_load_percent(p);
            if (screen_on && load >= TASK_BUSY_THRESHOLD) {
                set_user_nice(p, 0);
                set_cpus_allowed_ptr(p, &all_mask);
            } else {
                set_user_nice(p, 10);
                set_cpus_allowed_ptr(p, &little_mask);
            }
        }
    }

    rcu_read_unlock();
}

/* restrict all tasks to little cores (screen-off) */
static void restrict_all_to_little(void)
{
    struct task_struct *p;
    rcu_read_lock();
    for_each_process(p) {
        if (!p->mm)
            continue;
        set_user_nice(p, 10);
        set_cpus_allowed_ptr(p, &little_mask);
    }
    rcu_read_unlock();
}

/* offline/online big cores */
static void try_offline_big_cores(void)
{
#ifdef CONFIG_HOTPLUG_CPU
    int cpu;
    for (cpu = BIG_START; cpu <= BIG_END; cpu++) {
        if (!cpu_possible(cpu))
            continue;
        if (cpu_online(cpu))
            cpu_down(cpu);
    }
#endif
}

static void try_online_big_cores(void)
{
#ifdef CONFIG_HOTPLUG_CPU
    int cpu;
    for (cpu = BIG_START; cpu <= BIG_END; cpu++) {
        if (!cpu_possible(cpu))
            continue;
        if (!cpu_online(cpu))
            cpu_up(cpu);
    }
#endif
}

/* set big core frequency */
static void set_big_core_freq(unsigned int khz)
{
#ifdef CONFIG_CPU_FREQ
    int cpu;
    struct cpufreq_policy *policy;

    for_each_online_cpu(cpu) {
        if (!cpumask_test_cpu(cpu, &big_mask))
            continue;

        policy = cpufreq_cpu_get(cpu);
        if (!policy)
            continue;

        cpufreq_driver_target(policy, khz, CPUFREQ_RELATION_L);
        cpufreq_cpu_put(policy);
    }
#endif
}

/* input device wakeup callback */
static int set_input_wakeup_cb(struct device *dev, void *data)
{
    bool enable = *(bool *)data;
    if (dev->class == &input_class) {
        device_set_wakeup_capable(dev, enable);
        device_set_wakeup_enable(dev, enable);
    }
    return 0;
}

static void set_input_wakeup(bool enable)
{
    bool en = enable;
    class_for_each_device(&input_class, NULL, &en, set_input_wakeup_cb);
}

/* idle delayed work */
static void idle_work_func(struct work_struct *work)
{
    if (!screen_on)
        return;

    if (time_after(jiffies, last_touch_jiffies + msecs_to_jiffies(TOUCH_IDLE_MS))) {
        pc_set_persistent_limit(IDLE_FORCE_FREQ_KHZ);
        restrict_all_to_little();
        set_big_core_freq(BIG_CORE_IDLE_FREQ_KHZ);
    }
}
static DECLARE_DELAYED_WORK(idle_dwork, idle_work_func);

static void schedule_idle_detection(void)
{
    cancel_delayed_work(&idle_dwork);
    schedule_delayed_work(&idle_dwork, msecs_to_jiffies(IDLE_TRIGGER_MS));
}

/* cold start boost work */
static void cold_start_work(struct work_struct *work)
{
    if (!screen_on)
        return;

    set_big_core_freq(ACTIVE_FREQ_KHZ);
    try_online_big_cores();
    promote_fg_if_busy();
    pc_set_persistent_limit(ACTIVE_FREQ_KHZ);
}
static DECLARE_DELAYED_WORK(cold_start_dwork, cold_start_work);

/* screen-on / screen-off policies */
static void policy_screen_on(void)
{
    set_input_wakeup(true);
    try_online_big_cores();

    set_big_core_freq(BIG_CORE_MID_FREQ_KHZ);

    pc_set_persistent_limit(ACTIVE_FREQ_KHZ);

    promote_fg_if_busy();

    if (fg_pid) {
        struct task_struct *fg_task = find_task_by_vpid(fg_pid);
        if (fg_task && fg_task->mm) {
            fg_snap.prev_utime = fg_task->utime;
            fg_snap.prev_stime = fg_task->stime;
            fg_snap.prev_jiffies = jiffies;
        }
    }

    /* schedule cold start boost 0.5s */
    cancel_delayed_work(&cold_start_dwork);
    schedule_delayed_work(&cold_start_dwork, msecs_to_jiffies(COLD_START_BOOST_MS));

    schedule_idle_detection();
}

static void policy_screen_off(void)
{
    set_input_wakeup(false);
    pc_set_persistent_limit(IDLE_FORCE_FREQ_KHZ);
    restrict_all_to_little();
    try_offline_big_cores();
    set_big_core_freq(BIG_CORE_IDLE_FREQ_KHZ);
    cancel_delayed_work_sync(&idle_dwork);
    cancel_delayed_work_sync(&cold_start_dwork);
}

/* fb notifier */
static int fb_notif_call(struct notifier_block *nb,
                         unsigned long event, void *data)
{
    int *blank;
    if (event != FB_EVENT_BLANK) return NOTIFY_DONE;

    blank = data ? *(int **)(&data) : NULL;
    if (!blank) return NOTIFY_DONE;

    if (*blank == FB_BLANK_UNBLANK) {
        screen_on = true;
        last_touch_jiffies = jiffies;
        policy_screen_on();
    } else {
        screen_on = false;
        policy_screen_off();
    }
    return NOTIFY_OK;
}
static struct notifier_block fb_notifier = { .notifier_call = fb_notif_call };

/* input handler */
static void fa_input_event(struct input_handle *handle,
                           unsigned int type, unsigned int code, int value)
{
    if (!screen_on)
        return;
    if (type == EV_ABS || type == EV_KEY || type == EV_SYN) {
        last_touch_jiffies = jiffies;
        promote_fg_if_busy();
        schedule_idle_detection();
    }
}

static int fa_input_connect(struct input_handler *handler,
                            struct input_dev *dev,
                            const struct input_device_id *id)
{
    struct input_handle *h;
    int err;
    h = kzalloc(sizeof(*h), GFP_KERNEL);
    if (!h) return -ENOMEM;
    h->dev = dev;
    h->handler = handler;
    h->name = "frame_aware_unfair";
    err = input_register_handle(h);
    if (err) { kfree(h); return err; }
    err = input_open_device(h);
    if (err) { input_unregister_handle(h); kfree(h); return err; }
    return 0;
}

static void fa_input_disconnect(struct input_handle *handle)
{
    if (!handle) return;
    input_close_device(handle);
    input_unregister_handle(handle);
    kfree(handle);
}

static const struct input_device_id fa_ids[] = { { .driver_info = 1 }, { } };
static struct input_handler fa_input_handler = {
    .event = fa_input_event,
    .connect = fa_input_connect,
    .disconnect = fa_input_disconnect,
    .name = "frame_aware_unfair",
    .id_table = fa_ids,
};

/* sysfs fg_pid */
static ssize_t fg_pid_store(struct kobject *k, struct kobj_attribute *a,
                            const char *buf, size_t count)
{
    pid_t v;
    if (!kstrtoint(buf, 10, &v)) {
        mutex_lock(&fg_lock);
        fg_pid = v;
        if (screen_on) {
            struct task_struct *fg_task = find_task_by_vpid(fg_pid);
            if (fg_task && fg_task->mm) {
                fg_snap.prev_utime = fg_task->utime;
                fg_snap.prev_stime = fg_task->stime;
                fg_snap.prev_jiffies = jiffies;
            }

            set_big_core_freq(ACTIVE_FREQ_KHZ);
            try_online_big_cores();

            promote_fg_if_busy();
            pc_set_persistent_limit(ACTIVE_FREQ_KHZ);
        }
        mutex_unlock(&fg_lock);
    }
    return count;
}


static ssize_t fg_pid_show(struct kobject *k, struct kobj_attribute *a, char *buf)
{ return sprintf(buf, "%d\n", fg_pid); }

static struct kobj_attribute fg_attr =
    __ATTR(fg_pid, 0644, fg_pid_show, fg_pid_store);

/* init/exit */
static int __init fa_init(void)
{
    int rc;
    init_masks();
    last_touch_jiffies = jiffies;

    fb_register_client(&fb_notifier);
    rc = input_register_handler(&fa_input_handler);
    if (rc)
        pr_warn("frame_aware_unfair: input register failed (%d)\n", rc);

    set_input_wakeup(true);

    fa_kobj = kobject_create_and_add("frame_aware", kernel_kobj);
    if (fa_kobj)
        sysfs_create_file(fa_kobj, &fg_attr.attr);

    pr_info("frame_aware_unfair: loaded (fg: all-core, busy-bg: all-core, big-core dynamic freq, cold start boost)\n");
    return 0;
}

static void __exit fa_exit(void)
{
    input_unregister_handler(&fa_input_handler);
    fb_unregister_client(&fb_notifier);

    cancel_delayed_work_sync(&idle_dwork);
    cancel_delayed_work_sync(&cold_start_dwork);
    set_input_wakeup(true);

    if (fa_kobj) {
        sysfs_remove_file(fa_kobj, &fg_attr.attr);
        kobject_put(fa_kobj);
    }
    pr_info("frame_aware_unfair: unloaded\n");
}

module_init(fa_init);
module_exit(fa_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Unfair Power Scheduler (Event Driven Low Power Final)");
