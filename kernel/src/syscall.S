.section .rodata.syscall_table, "a"
.p2align 3
.globl syscall_table
.type syscall_table, @object
syscall_table:
    .quad syscall_process_exit
    .quad syscall_thread_set_pointer
    .quad syscall_futex_wait
    .quad syscall_futex_wake
    .quad syscall_not_implemented # 4 reserved
    .quad syscall_file_close
    .quad syscall_file_read
    .quad syscall_file_write
    .quad syscall_file_seek
    .quad syscall_clock_get
    .quad syscall_memory_map
    .quad syscall_memory_unmap
    .quad syscall_file_ioctl
    .quad syscall_file_dup
    .quad syscall_file_dup2
    .quad syscall_process_fork
    .quad syscall_process_exec
    .quad syscall_process_wait
    .quad syscall_process_getpid
    .quad syscall_process_getppid
    .quad syscall_process_getpgid
    .quad syscall_process_setpgid
    .quad syscall_process_getsid
    .quad syscall_process_setsid
    .quad syscall_process_kill
    .quad syscall_file_chdir
    .quad syscall_file_getcwd
    .quad syscall_not_implemented # 27 reserved
    .quad syscall_not_implemented # 28 reserved
    .quad syscall_not_implemented # 29 reserved
    .quad syscall_file_fcntl
    .quad syscall_file_pipe
    .quad syscall_file_readdir
    .quad syscall_not_implemented # 33 reserved
    .quad syscall_not_implemented # 34 reserved
    .quad syscall_clock_sleep
    .quad syscall_not_implemented # 36 reserved
    .quad syscall_process_gettid
    .quad syscall_not_implemented # 38 reserved
    .quad syscall_not_implemented # 39 reserved
    .quad syscall_file_poll
    .quad syscall_system_uname
    .quad syscall_signal_action
    .quad syscall_signal_mask
    .quad syscall_signal_return
    .quad syscall_signal_fd
    .quad syscall_file_openat
    .quad syscall_file_accessat
    .quad syscall_file_statat
    .quad syscall_file_readlinkat
    .quad syscall_file_unlinkat
    .quad syscall_file_mkdirat
    .quad syscall_file_fchmodat
    .quad syscall_file_renameat
    .quad syscall_file_linkat
    .quad syscall_file_symlinkat
    .quad syscall_signal_altstack
    .quad syscall_signal_pending
    .quad syscall_signal_suspend
    .quad syscall_signal_timed_wait
    .quad syscall_epoll_create
    .quad syscall_epoll_ctl
    .quad syscall_epoll_wait
    .quad syscall_inotify_init
    .quad syscall_inotify_add
    .quad syscall_inotify_remove
    .quad syscall_timerfd_create
    .quad syscall_timerfd_settime
    .quad syscall_timerfd_gettime
    .quad syscall_thread_create
    .quad syscall_thread_exit
    .quad syscall_file_umask
    .quad syscall_file_umount
    .quad syscall_process_setpriority
    .quad syscall_process_getpriority
    .quad syscall_memory_protect
    .quad syscall_memory_advise
    .quad syscall_thread_yield
    .quad syscall_thread_kill
    .quad syscall_thread_set_name
    .quad syscall_thread_get_name
    .quad syscall_file_mount
    .quad syscall_eventfd_create
    .quad syscall_file_statfs
    .quad syscall_process_waitid
    .quad syscall_socket_create
    .quad syscall_socket_pair
    .quad syscall_socket_bind
    .quad syscall_socket_connect
    .quad syscall_socket_name
    .quad syscall_socket_option
    .quad syscall_socket_shutdown
    .quad syscall_socket_send
    .quad syscall_socket_receive
    .quad syscall_socket_listen
    .quad syscall_socket_accept
    .quad syscall_socket_peercred
    .quad syscall_system_power
    .quad syscall_file_umount_nofollow
    .quad syscall_file_sync
    .quad syscall_process_nofile
    .quad syscall_process_parent_signal
    .quad syscall_process_getmain_tid
    .quad syscall_file_writev
    .quad syscall_file_mknodat
    .quad syscall_clock_set
    .quad syscall_clock_getres
    .quad syscall_system_getcpu
    .quad syscall_system_sethostname
    .quad syscall_file_utimensat
    .quad syscall_clock_nanosleep
    .quad syscall_sched_getaffinity
    .quad syscall_sched_setaffinity
    .quad syscall_module_control
    .quad syscall_process_get_ids
    .quad syscall_process_set_id
    .quad syscall_process_set_res_ids
    .quad syscall_process_getgroups
    .quad syscall_process_setgroups
    .quad syscall_not_implemented # 119 reserved
    .quad syscall_file_fchownat
    .quad syscall_process_set_re_ids
    .quad syscall_file_flock
    .quad syscall_file_ftruncate
    .quad syscall_file_fsync
.size syscall_table, . - syscall_table

.globl syscall_table_count
.type syscall_table_count, @object
syscall_table_count:
    .quad (. - syscall_table) / 8
.size syscall_table_count, . - syscall_table_count
