"""The workbench shell. Navigation uses the existing notebook as the source of truth."""
import tkinter as tk
from tkinter import ttk
from tkinter.font import Font
import workbench_theme as ui
from workbench_theme import BG, PAPER, INK, MUTED, EDGE, FONT, SMALL, BOLD, TITLE, MONO, icon

PAGES = (('监控总览', 'overview'), ('IMU 状态分析', 'pulse'),
         ('GPIMU 分析', 'layers'), ('命令发送', 'terminal'))


def rule(parent, margin=12):
    tk.Frame(parent, width=1, height=20, bg=EDGE).pack(side='left', padx=margin)


def header(app):
    root = app.root
    bar = tk.Frame(root, bg=PAPER, padx=16, pady=11)
    bar.pack(fill='x')
    app.menu_button = tk.Menubutton(bar, image=icon(root, 'menu', MUTED, 18), bg=PAPER,
                                    activebackground=ui.WASH, relief='flat', bd=0, cursor='hand2')
    app.menu_button.pack(side='left', padx=(0,12))
    tk.Label(bar, image=icon(root, 'mark', size=34), bg=PAPER).pack(side='left')
    tk.Label(bar, text='RAWIMU', bg=PAPER, fg=INK,
             font=('Segoe UI', -20, 'bold')).pack(side='left', padx=(6,0))
    rule(bar, 17)
    app.nav_index = tk.IntVar(master=root, value=0)
    app.nav_buttons = []
    for i, (label, glyph) in enumerate(PAGES):
        control = ttk.Radiobutton(bar, style='Nav.TRadiobutton', text='  '+label,
                                  image=icon(root, glyph, MUTED, 17), compound='left',
                                  variable=app.nav_index, value=i, cursor='hand2',
                                  command=lambda index=i: app.notebook.select(index))
        control.pack(side='left', padx=2)
        app.nav_buttons.append(control)
        root.bind('<Control-Key-%d>' % (i+1), lambda e, index=i: app.notebook.select(index))
    app.state_var = tk.StringVar(master=root, value='未连接')
    app.source_badge = tk.Label(bar, textvariable=app.state_var, bg=PAPER, fg=INK,
                                compound='left', font=BOLD, padx=3)
    app.source_badge.pack(side='right', padx=(12,0))
    app.device_info_var = tk.StringVar(master=root)
    app.device_label = tk.Label(bar, textvariable=app.device_info_var, bg=PAPER,
                                fg=MUTED, anchor='e', font=SMALL)
    app.device_label.pack(side='left', fill='x', expand=True, padx=(6,0))
    app.device_label.bind('<Configure>', lambda e: app.device_label.configure(wraplength=max(210,e.width-8)))
    tk.Frame(root, height=1, bg=ui.GRID).pack(fill='x')


def footer(app):
    frame = tk.Frame(app.root, bg=PAPER, padx=18, pady=7)
    frame.pack(side='bottom', fill='x')
    metrics = tk.Frame(frame, bg=PAPER)
    metrics.pack(fill='x')
    app.metrics_var = tk.StringVar(master=frame)
    ttk.Button(metrics, text='诊断详情', style='Soft.TButton',
               command=app.open_details).pack(side='right', padx=(12,0))
    app.readouts = []
    for label in ('采样率', '平均间隔', '温度', '|a|', 'IMU 帧', 'GPIMU 帧', 'CRC 错误'):
        block = tk.Frame(metrics, bg=PAPER)
        block.pack(side='left', expand=True, anchor='w')
        tk.Label(block, text=label, bg=PAPER, fg=MUTED, font=SMALL).pack(side='left', padx=(0,4))
        value = tk.Label(block, bg=PAPER, fg=INK, font=(MONO,-15,'bold'))
        value.pack(side='left')
        app.readouts.append(value)
    status = tk.Frame(frame, bg=PAPER)
    status.pack(fill='x', pady=(4,1))
    app.cal_var = tk.StringVar(master=frame)
    tk.Label(status, textvariable=app.cal_var, bg=PAPER, fg=MUTED, font=SMALL).pack(side='left')
    app.cal_progress = ttk.Progressbar(status, maximum=100, length=65)
    app.cal_progress.pack(side='left', padx=(8,16))
    app.record_var = tk.StringVar(master=frame)
    app.record_label = tk.Label(status, textvariable=app.record_var, bg=PAPER, fg=MUTED,
                                font=SMALL, anchor='w')
    app.record_label.pack(side='right', padx=(12,0))
    app.message_var = tk.StringVar(master=frame)
    app.message_label = tk.Label(status, textvariable=app.message_var, bg=PAPER, fg=MUTED,
                                 font=SMALL, anchor='w', justify='left')
    app.message_label.pack(side='left', fill='x', expand=True)
    status.bind('<Configure>', lambda e: app.record_label.configure(wraplength=max(220,e.width//2)))
    app.cursor_var = tk.StringVar(master=frame, value='移动鼠标读取同步样本')
    tk.Label(frame, textvariable=app.cursor_var, bg=PAPER, fg='#4a5874',
             font=(MONO,-12), anchor='w').pack(fill='x')


def attitude(app, parent, scene_class):
    left = tk.Frame(parent, bg=BG)
    parent.add(left, weight=1)
    card = ui.rounded(tk.Frame(left, bg=PAPER))
    card.pack(fill='both', expand=True)
    top = tk.Frame(card, bg=PAPER)
    top.pack(fill='x', padx=14, pady=(10,4))
    tk.Label(top, text='三维姿态', bg=PAPER, fg=INK, font=TITLE).pack(side='left')
    tk.Label(top, text='F-22', bg=PAPER, fg=MUTED, font=(MONO,-13)).pack(side='left', padx=6)
    ttk.Button(top, text=' 恢复视角', style='Quiet.TButton', command=app.reset_view,
               image=icon(app.root,'reset',MUTED), compound='left').pack(side='right')
    cards = tk.Frame(card, bg=PAPER)
    cards.pack(fill='x', padx=10, pady=(2,6))
    app._angle_font = Font(root=app.root, family=MONO, size=19, weight='bold')
    cards.bind('<Configure>', app.on_angles_resize)
    app.angle_vars = [tk.StringVar(master=card, value='—') for _ in range(3)]
    for k, name in enumerate(('横滚 Roll °','俯仰 Pitch °','航向 Yaw °')):
        cards.columnconfigure(k, weight=1, uniform='angle')
        stack = tk.Frame(cards, bg=PAPER)
        stack.grid(row=0, column=k, sticky='ew', padx=2)
        tk.Label(stack, text=name, bg=PAPER, fg=MUTED, font=SMALL).pack()
        tk.Label(stack, textvariable=app.angle_vars[k], bg=PAPER, fg=app.COLORS[k],
                 font=app._angle_font).pack(fill='x')
    app.cv3d = tk.Canvas(card, bg='#edf3fb', width=1, height=1, highlightthickness=0)
    app.cv3d.pack(fill='both', expand=True, padx=12)
    app.scene = scene_class(app.cv3d, app.cfg)
    note = tk.Label(card, text='X 前   Y 右   Z 下     ·     航向积分可能漂移', bg=PAPER,
                    fg=MUTED, font=SMALL)
    note.pack(pady=(5,8))
    current = ui.rounded(tk.Frame(left, bg=PAPER))
    current.pack(fill='x', pady=(9,0))
    app.current_group = tk.Label(current, bg=PAPER, fg=INK, font=BOLD)
    app.current_group.grid(row=0, column=0, columnspan=2, sticky='w', padx=13, pady=(9,3))
    fields = [tk.StringVar(master=left, value='—') for _ in range(4)]
    app.status_word_var, app.status_byte_var, app.counter_var, app.status_temp_var = fields
    names = ('状态字  u32', '状态字节  [15:8]', '采样计数  [7:0]', '温度  [31:16]')
    slots = []
    for k, name in enumerate(names):
        col = k%2
        current.columnconfigure(col, weight=1, uniform='fields')
        slot = tk.Frame(current, bg=PAPER)
        slot.grid(row=k//2+1, column=col, padx=13, sticky='ew', pady=(0,7))
        caption = tk.Label(slot, text=name, bg=PAPER, fg=MUTED, font=SMALL)
        value = tk.Label(slot, textvariable=fields[k], bg=PAPER, fg=INK, font=(MONO,-15,'bold'))
        slots.append((caption,value))

    def fit(event):
        compact = event.height < 600
        if compact == getattr(left, '_compact', None):
            return
        left._compact = compact
        for i, (caption, value) in enumerate(slots):
            caption.configure(text=('状态字','状态字节','计数','温度')[i] if compact else names[i])
            caption.pack(side='left' if compact else 'top', anchor='w')
            value.configure(font=(MONO, -14 if compact else -15, 'bold'))
            value.pack(side='right' if compact else 'top', anchor='w')
        if compact:
            note.pack_forget()
            app.current_group.grid_remove()
            current.configure(pady=5)
        else:
            note.pack(pady=(5,8))
            app.current_group.grid()
            current.configure(pady=0)
    left.bind('<Configure>', fit)
    return left


def fit_toolbar(app, width):
    narrow = width < 1260
    if narrow == getattr(app, '_narrow', None):
        return
    app._narrow = narrow
    for key, button in enumerate(app.nav_buttons):
        button.configure(text=('' if narrow else '  ')+PAGES[key][0],
                         compound='text' if narrow else 'left')
    app.source_caption.configure(text='' if narrow else '数据源')
    app.btn_ports.configure(text='' if narrow else ' 刷新')
    app.baud_caption.configure(text='' if narrow else '波特率')
    app._speed_caption()
    app.btn_rec.configure(compound='text' if narrow else 'left')
    app.btn_raw.configure(compound='text' if narrow else 'left')
    app.speed_box.configure(width=4 if narrow else 5)
    app.source_box.configure(width=9 if narrow else 10)
    app.port_box.configure(width=7 if narrow else 8)
    app.baud_box.configure(width=7 if narrow else 8)
    if narrow:
        app.restore_button.pack_forget()
    else:
        app.restore_button.pack(side='left', padx=6)


def analysis_controls(app, right, axis_modes):
    bar = tk.Frame(right, bg=BG)
    bar.pack(fill='x', padx=4, pady=(0,5))
    app.window_var = tk.StringVar(master=bar, value='%g' % app.cfg['window_s'])
    app.window_box = ttk.Combobox(bar, textvariable=app.window_var, width=3,
                                  state='readonly', values=('10', '30', '60'))
    app.window_box.pack(side='left')
    app.window_box.bind('<<ComboboxSelected>>', lambda e: app.on_window())
    tk.Label(bar, text='秒', bg=BG, fg=MUTED, font=SMALL).pack(side='left', padx=(3,8))
    for var, items, width, callback in (
            (app.time_axis_var, tuple(axis_modes), 12, app.on_axis_changed),
            (app.measurement_var, ('原始物理量', '解算补偿量'), 9, app.on_measurement_changed)):
        field = ttk.Combobox(bar, textvariable=var, values=items, state='readonly', width=width)
        field.pack(side='left', padx=(0,6))
        field.bind('<<ComboboxSelected>>', callback)
    app.freeze_text = tk.StringVar(master=app.root, value='冻结显示')
    app.btn_freeze = ttk.Button(bar, textvariable=app.freeze_text, style='Tool.TButton', image=icon(app.root,'pause'),
                                compound='left', command=app.toggle_freeze)
    app.btn_freeze.pack(side='left', padx=(2,6))
    ttk.Button(bar, text='清空数据', style='Tool.TButton', command=app.clear_data).pack(side='left')
    app.restore_button = ttk.Button(bar, text='恢复布局', style='Tool.TButton', command=app.restore_layout)
    app.btn_performance = ttk.Button(bar, text=' 静态性能', style='Tool.TButton', image=icon(app.root,'bars',ui.BLUE),
                                     compound='left', command=app.open_performance_window)
    app.btn_performance.pack(side='right')
    app.btn_axes = ttk.Button(bar, text=' 六轴分析', style='Tool.TButton', image=icon(app.root,'axes',ui.BLUE),
                              compound='left', command=app.open_axes_window)
    app.btn_axes.pack(side='right', padx=6)
    return bar
