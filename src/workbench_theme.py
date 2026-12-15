"""Shared Tk controls, chart surfaces and vector marks for RAWIMU Workbench."""
import sys
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageTk, ImageDraw

BG, PAPER, INK, MUTED = '#f1f3f6', '#ffffff', '#191c23', '#626b7b'
EDGE, GRID, WASH = '#dfe3ea', '#eaedf2', '#f6f7fa'
BLUE, TEAL, CORAL = '#3658eb', '#008b76', '#e35840'
AXES = (CORAL, TEAL, BLUE)
SIGNALS = (BLUE, '#db7627')
FAMILY = 'PingFang SC' if sys.platform == 'darwin' else 'Microsoft YaHei UI'
MONO = 'Menlo' if sys.platform == 'darwin' else 'Consolas'
FONT, SMALL, BOLD = (FAMILY, -13), (FAMILY, -12), (FAMILY, -13, 'bold')
TITLE = (FAMILY, -15, 'bold')
_S = 4
_FILTER = getattr(Image, 'Resampling', Image).LANCZOS


def _image(root, image, size):
    result = ImageTk.PhotoImage(image.resize(size, _FILTER), master=root)
    root._workbench_images.append(result)
    return result


def _tile(root, fill, outline=None, radius=8):
    # Tk tiles (rather than scales) the middle. A wide tile keeps a button to
    # one centre blit even on Windows with software compositing.
    w, h = 164, 48
    im = Image.new('RGBA', (w*_S, h*_S))
    ImageDraw.Draw(im).rounded_rectangle((0, 0, w*_S-1, h*_S-1), radius*_S, fill=fill,
                                         outline=outline, width=_S)
    return _image(root, im, (w, h))


def icon(root, name, color=INK, size=16):
    key = name, color, size
    if key in root._workbench_icons:
        return root._workbench_icons[key]
    unit = size*_S / 24.
    im = Image.new('RGBA', (size*_S, size*_S))
    draw = ImageDraw.Draw(im)
    def points(coords):
        return tuple(round(x*unit) for x in coords)
    def line(*xy, width=2, ink=color):
        draw.line(points(xy), fill=ink, width=round(width*unit), joint='curve')
    def box(x, y, w, h, fill=None, radius=1.5):
        draw.rounded_rectangle(points((x, y, x+w, y+h)), radius*unit, outline=color,
                               width=round(1.8*unit), fill=fill)
    if name == 'mark':
        box(1, 1, 22, 22, color, 6)
        for x, height in ((5, 3), (8.5, 9), (12, 15), (15.5, 7), (19, 3)):
            line(x, 12-height/2, x, 12+height/2, width=1.8, ink='white')
    elif name == 'menu':
        for y in (6, 12, 18):
            line(3, y, 21, y)
    elif name == 'down':
        line(5, 9, 12, 16, 19, 9, width=2.7)
    elif name == 'overview':
        for y in (3, 14):
            for x in (3, 14):
                box(x, y, 7, 7)
    elif name == 'pulse':
        line(1, 12, 6, 12, 9, 4, 14, 20, 17, 12, 23, 12)
    elif name == 'layers':
        line(2, 7, 12, 2, 22, 7, 12, 12, 2, 7)
        for y in (12, 17):
            line(2, y, 12, y+5, 22, y)
    elif name == 'terminal':
        box(2, 4, 20, 16, radius=3)
        line(6, 8, 10, 12, 6, 16)
        line(12, 16, 17, 16)
    elif name == 'folder':
        line(2, 19, 2, 5, 9, 5, 12, 8, 22, 8, 22, 19, 2, 19)
        line(2, 11, 22, 11)
    elif name == 'record':
        draw.ellipse(points((3, 3, 21, 21)), outline=color, width=round(2*unit))
        draw.ellipse(points((8, 8, 16, 16)), fill=color)
    elif name == 'pause':
        for x in (8, 16):
            line(x, 4, x, 20, width=3)
    elif name == 'play':
        draw.polygon(points((6, 3, 21, 12, 6, 21)), fill=color)
    elif name == 'bars':
        for x, y in ((4, 13), (10, 5), (16, 9)):
            box(x, y, 3, 20-y, fill=color, radius=1)
    elif name == 'axes':
        for y in (5, 12, 19):
            line(2, y, 7, y, 9, y-3, 13, y+3, 15, y, 22, y, width=1.7)
    elif name == 'reset':
        draw.arc(points((4, 4, 20, 20)), 215, 510, fill=color, width=round(2*unit))
        line(4, 4, 4, 10, 10, 10)
    elif name == 'table':
        box(3, 3, 18, 18, radius=3)
        line(3, 9, 21, 9)
        line(10, 9, 10, 21)
    elif name == 'connect':
        line(8, 2, 8, 8)
        line(16, 2, 16, 8)
        line(5, 8, 19, 8, 19, 12, 16, 17, 8, 17, 5, 12, 5, 8)
        line(12, 17, 12, 22)
    elif name == 'stop':
        box(5, 5, 14, 14, color, 3)
    elif name == 'dot':
        draw.ellipse(points((5, 5, 19, 19)), fill=color)
    else:
        raise ValueError(name)
    result = _image(root, im, (size, size))
    root._workbench_icons[key] = result
    return result


def install(root):
    root._workbench_icons, root._workbench_images = {}, []
    root.configure(bg=BG)
    root.option_add('*Font', FONT)
    root.option_add('*TCombobox*Listbox.font', FONT)
    root.option_add('*TCombobox*Listbox.selectBackground', BLUE)
    root.iconphoto(True, icon(root, 'mark', INK, 48))
    style = ttk.Style(root)
    style.theme_use('clam')
    style.configure('.', background=BG, foreground=INK, font=FONT, borderwidth=0,
                    troughcolor=GRID, bordercolor=EDGE, lightcolor=EDGE, darkcolor=EDGE)
    style.configure('TLabel', background=PAPER)
    style.configure('TCheckbutton', background=PAPER)
    style.configure('TPanedwindow', background=BG)
    style.configure('Sash', sashthickness=9, gripsize=0, background=BG)
    tiles = {}
    def element(name, default, states=(), radius=8):
        def tile(v):
            if (v, radius) not in tiles:
                tiles[v, radius] = _tile(root, *v, radius=radius)
            return tiles[v, radius]
        style.element_create(name, 'image', tile(default),
                             *((state, tile(v)) for state, v in states),
                             border=radius+1, padding=0, width=18, height=18, sticky='nsew')

    def control(name, base, hover, fg=INK, selected=None, padding=(12, 6), font=FONT):
        kind = 'Radiobutton' if name.endswith('TRadiobutton') else 'Button'
        field = 'Workbench.' + name
        states = [('disabled', (WASH,)), ('pressed', ('#dce3f5',)),
                  ('selected', selected or ('#e4ebff',)), ('focus', (base[0], BLUE)), ('active', hover)]
        if fg == PAPER:
            states[1] = ('pressed', ('#3b4456',))
        element(field, base, states)
        style.layout(name, [(field, {'sticky':'nsew', 'children':[
            (kind+'.padding', {'sticky':'nsew', 'children':[(kind+'.label', {'sticky':'nsew'})]})]})])
        style.configure(name, font=font, foreground=fg, padding=padding, anchor='center',
                        width=0, background=PAPER, compound='left')
        style.map(name, foreground=[('disabled', '#9299a6'), ('selected', BLUE), ('pressed', fg)],
                  background=[('disabled', PAPER), ('active', PAPER)])
    control('TButton', (PAPER, EDGE), (WASH, '#cbd2df'))
    control('Accent.TButton', (INK,), ('#353b49',), PAPER, padding=(14, 6), font=BOLD)
    control('Soft.TButton', (WASH,), ('#e7ecf6',), padding=(10, 6))
    control('Tool.TButton', (PAPER, EDGE), (PAPER, '#c5ccd8'), padding=(11, 6))
    style.configure('Tool.TButton', background=BG)
    style.map('Tool.TButton', background=[('disabled', BG), ('active', BG)])
    control('Quiet.TButton', (PAPER,), (WASH,), MUTED, padding=(8, 5))
    control('Nav.TRadiobutton', (PAPER,), (WASH,), MUTED, ('#e9edff',), (14, 8), BOLD)
    control('Mode.TRadiobutton', (WASH,), ('#edf0f7',), MUTED, ('#e9edff',), (8, 5), SMALL)
    # A single low-profile track for the file position and the calibration meter.
    style.element_create('Workbench.track', 'image', _tile(root, GRID, radius=3),
                         width=6, height=6, border=3, padding=0)
    style.element_create('Workbench.pbar', 'image', _tile(root, TEAL, radius=3),
                         width=6, height=6, border=3, padding=0)
    style.layout('Horizontal.TProgressbar', [('Workbench.track', {'sticky':'ew', 'children':[
        ('Workbench.pbar', {'side':'left', 'sticky':'ns'})]})])
    style.element_create('Workbench.slider', 'image', _image(root, _knob(), (18,18)))
    track = Image.new('RGBA', (128*_S,18*_S))
    ImageDraw.Draw(track).rounded_rectangle((0,7*_S,128*_S-1,11*_S),2*_S,fill='#d9e0ec')
    style.element_create('Workbench.trough', 'image', _image(root,track,(128,18)),
                         width=12, height=18, border=3, padding=0)
    style.layout('Horizontal.TScale', [('Workbench.trough', {'sticky':'ew', 'children':[
        ('Workbench.slider', {'side':'left', 'sticky':''})]})])
    for kind in ('Entry', 'Combobox'):
        name = 'Workbench.'+kind+'.field'
        element(name, (WASH, EDGE), [('disabled', (WASH,)), ('focus', (PAPER, BLUE)),
                                       ('active', (PAPER, '#c5ccd8'))], 7)
        children = [(kind+'.padding', {'sticky':'nsew', 'expand':1,
                    'children':[(kind+'.textarea', {'sticky':'nsew'})]})]
        if kind == 'Combobox':
            style.element_create('Workbench.downarrow', 'image', icon(root, 'down', MUTED, 13),
                                 width=23, sticky='')
            children.insert(0, ('Workbench.downarrow', {'side':'right','sticky':'ns'}))
        style.layout('T'+kind, [(name, {'sticky':'nsew', 'children':children})])
        style.configure('T'+kind, padding=(9, 6, 4, 6), fieldbackground=WASH, foreground=INK)
        style.map('T'+kind, foreground=[('disabled','#969dab'),('readonly', INK)],
                  fieldbackground=[('readonly',WASH)], selectbackground=[('readonly',WASH)],
                  selectforeground=[('readonly',INK)])
    style.configure('TNotebook', background=BG, tabmargins=(0, 0, 0, 7))
    style.layout('TNotebook', [('Notebook.padding', {'sticky':'nsew'})])
    element('Workbench.tab', (BG,), [('selected',(PAPER,)), ('active',('#e5e9ef',))])
    style.layout('TNotebook.Tab', [('Workbench.tab', {'sticky':'nsew', 'children':[
        ('Notebook.padding', {'sticky':'nsew', 'children':[('Notebook.label', {'sticky':''})]})]})])
    style.configure('TNotebook.Tab', padding=(16, 7), font=BOLD, foreground=MUTED)
    style.map('TNotebook.Tab', foreground=[('selected', BLUE)], expand=[('selected',(0,0,0,0))],
              padding=[('selected',(16,7))], background=[('selected',BG),('active',BG)])
    style.configure('Horizontal.TScale', background=PAPER)
    style.layout('Pages.TNotebook.Tab', [])
    style.configure('Pages.TNotebook', tabmargins=0, borderwidth=0, background=BG, padding=0)
    style.configure('Treeview', background=PAPER, fieldbackground=PAPER, font=(MONO,-14),
                    foreground=INK, rowheight=28, bordercolor=PAPER)
    style.configure('Treeview.Heading', background=WASH, foreground=MUTED, font=BOLD,
                    bordercolor=WASH, lightcolor=WASH, darkcolor=WASH, padding=(6, 6))
    style.map('Treeview', background=[('selected','#e6ebff')], foreground=[('selected',BLUE)])
    style.configure('TScrollbar', background='#c7cfdb', gripcount=0, arrowsize=12,
                    bordercolor=WASH, troughcolor=WASH, lightcolor=WASH, darkcolor=WASH)
    # Transparent corner masks are shared by every plot, never regenerated on a tick.
    cut = Image.new('RGBA', (24*_S,24*_S), BG)
    ImageDraw.Draw(cut).rounded_rectangle((0,0,24*_S-1,24*_S-1), 12*_S, fill=PAPER)
    root._workbench_corners = [_image(root, cut.crop((x*48,y*48,x*48+48,y*48+48)), (12,12))
                               for x,y in ((0,0),(1,0),(0,1),(1,1))]


def rounded(widget):
    # Corner images sit on the outer edge, leaving chart coordinates and bindings intact.
    for i, im in enumerate(getattr(widget._root(), '_workbench_corners', ())):
        tk.Label(widget, image=im, bd=0, padx=0, pady=0).place(
            relx=i%2, rely=i//2, anchor=('nw','ne','sw','se')[i], bordermode='outside')
    return widget


def _knob():
    im = Image.new('RGBA', (72,72))
    draw = ImageDraw.Draw(im)
    draw.ellipse((0,0,71,71), fill=PAPER, outline=BLUE, width=8)
    return im


def chart(parent):
    return rounded(tk.Canvas(parent, bg=PAPER, width=100, height=100, highlightthickness=0))


def masthead(parent, title, hint):
    bar = tk.Frame(parent, bg=PAPER, padx=18, pady=11)
    bar.pack(fill='x', pady=(0, 1))
    tk.Label(bar, image=icon(parent._root(), 'mark', size=28), bg=PAPER).pack(side='left')
    tk.Label(bar, text=title, bg=PAPER, fg=INK, font=(FAMILY, -17, 'bold')).pack(side='left', padx=9)
    tk.Label(bar, text=hint, bg=PAPER, fg=MUTED, font=SMALL).pack(side='right')
    return bar
