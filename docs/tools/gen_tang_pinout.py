#!/usr/bin/env python3
"""Tang Nano 20K pinout (top view, USB left) -> docs/tang_pinout.svg (ru) and docs/tang_pinout.en.svg.
Pins from fpga/tangnano20k.cst. Labels are written in Russian; EN maps them to English."""
import os
DOCS = os.path.join(os.path.dirname(__file__), "..")
# Top header = right header in USB-up view, bottom = left header.
C={'adc':'#1c7ed6','spi':'#2b8a3e','clk':'#e03131','otr':'#f08c00','drdy':'#ae3ec9','pwr':'#a61e4d','gnd':'#343a40','free':'#868e96','i2c':'#0c8599'}
top=[('5V','5V → ESP 5V','pwr'),('GND','GND → ESP','gnd'),('76','SCK → GPIO9','spi'),('80','OTR (АЦП)','otr'),
 ('42','IO0/MOSI → GPIO6','spi'),('41','IO1/MISO → GPIO7','spi'),('56','CLK 61.44 МГц','clk'),('54','—','free'),
 ('51','PA_EN (внутр., не трогать)','free'),('48','IO2 → GPIO15','spi'),('55','—','free'),('49','— (LCD_BL)','free'),
 ('86','CS → GPIO44','spi'),('79','— (WS2812)','free'),('GND','','free'),('3V3','','free'),
 ('72','DRDY → GPIO14','drdy'),('71','IO3 → GPIO16','spi'),('53','SDA → фронтенд','i2c'),('52','SCL → фронтенд','i2c')]
bot=[('73','D11 MSB · BIT1','adc'),('74','D10 · BIT2','adc'),('75','D9 · BIT3','adc'),('85','D8 · BIT4','adc'),
 ('77','D7 · BIT5','adc'),('15','— (LED0)','free'),('16','— (LED1)','free'),('27','D6 · BIT6','adc'),
 ('28','D5 · BIT7','adc'),('25','D4 · пад BIT9 (!)','adc'),('26','D3 · пад BIT8 (!)','adc'),('29','D2 · BIT10','adc'),
 ('30','D1 · BIT11','adc'),('31','D0 LSB · BIT12','adc'),('17','— (LED2)','free'),('20','— (LED5)','free'),
 ('19','— (LED4)','free'),('18','— (LED3)','free'),('3V3','','free'),('GND','GND → AD9226','gnd')]
W,H=1500,900; x0,dx=330,44; bx,by,bw,bh=250,330,960,250
o=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" font-family="DejaVu Sans,Arial,sans-serif">',
 f'<rect width="{W}" height="{H}" fill="#fff"/>',
 '<text x="30" y="40" font-size="24" font-weight="bold" fill="#212529">Tang Nano 20K — вид сверху, USB слева (Pheme-RX)</text>',
 '<text x="30" y="66" font-size="14" fill="#495057">Номер на пине — ножка FPGA. Подписи — что подключено. Серые — не используются. Все сигналы 3.3 В.</text>',
 f'<rect x="{bx}" y="{by}" width="{bw}" height="{bh}" rx="16" fill="#1e1f22" stroke="#000" stroke-width="2"/>',
 f'<rect x="{bx-38}" y="{by+bh/2-34}" width="56" height="68" rx="8" fill="#adb5bd" stroke="#495057" stroke-width="2"/>',
 f'<text x="{bx-10}" y="{by+bh/2+5}" font-size="13" text-anchor="middle" fill="#212529" transform="rotate(-90 {bx-10} {by+bh/2})">USB-C</text>',
 f'<rect x="{bx+bw/2-70}" y="{by+bh/2-60}" width="140" height="120" rx="6" fill="#343a40" stroke="#6c757d"/>',
 f'<text x="{bx+bw/2}" y="{by+bh/2-5}" font-size="17" text-anchor="middle" fill="#f1f3f5">GW2AR-18</text>',
 f'<text x="{bx+bw/2}" y="{by+bh/2+18}" font-size="12" text-anchor="middle" fill="#adb5bd">Tang Nano 20K</text>',
 f'<rect x="{bx+bw-120}" y="{by+bh/2-25}" width="70" height="50" rx="4" fill="#495057" stroke="#868e96"/>',
 f'<text x="{bx+bw-85}" y="{by+bh/2+5}" font-size="11" text-anchor="middle" fill="#ced4da">microSD</text>',
 f'<text x="{bx+bw-85}" y="{by+bh/2+42}" font-size="11" text-anchor="middle" fill="#ff8787">пусто!</text>']
def row(pins,y,up):
  for i,(p,lab,k) in enumerate(pins):
    x=x0+i*dx; used=k!='free'; col=C[k]
    o.append(f'<circle cx="{x}" cy="{y}" r="11" fill="{"#ffd43b" if used else "#495057"}" stroke="#000"/>')
    ty=y+(34 if up else -22)
    o.append(f'<text x="{x}" y="{ty}" font-size="12" font-weight="bold" text-anchor="middle" fill="{"#fff" if used else "#adb5bd"}" transform="rotate(-90 {x} {ty-4})" dy="4">{p}</text>' if len(p)>2 else
             f'<text x="{x}" y="{ty}" font-size="13" font-weight="bold" text-anchor="middle" fill="{"#fff" if used else "#adb5bd"}">{p}</text>')
    if lab:
      if up:
        ly=by-14; o.append(f'<text x="{x+4}" y="{ly}" font-size="13" fill="{col}" font-weight="{"bold" if used else "normal"}" transform="rotate(-60 {x+4} {ly})">{lab}</text>')
      else:
        ly=by+bh+16; o.append(f'<text x="{x+4}" y="{ly}" font-size="13" fill="{col}" font-weight="{"bold" if used else "normal"}" transform="rotate(60 {x+4} {ly})">{lab}</text>')
row(top,by+22,True); row(bot,by+bh-22,False)
o.append(f'<text x="{bx-200}" y="{by-120}" font-size="15" font-weight="bold" fill="#2b8a3e">→ к ESP32-S3</text>')
o.append(f'<text x="{bx-200}" y="{by-100}" font-size="13" fill="#495057">(JC4827W543)</text>')
o.append(f'<text x="{bx-200}" y="{by+bh+140}" font-size="15" font-weight="bold" fill="#1c7ed6">→ к AD9226</text>')
o.append(f'<text x="{bx-200}" y="{by+bh+160}" font-size="13" fill="#495057">D11…D0, BITn = пад модуля</text>')
L=[('adc','данные АЦП'),('clk','такт 61.44 МГц (тот же провод на CLK АЦП)'),('otr','OTR АЦП'),('spi','quad SPI'),('drdy','DRDY'),('i2c','I2C платы фронтенда'),('pwr','питание'),('gnd','земля')]
lx=30
for k,t in L:
  o.append(f'<rect x="{lx}" y="{H-60}" width="26" height="6" fill="{C[k]}"/><text x="{lx+32}" y="{H-52}" font-size="13" fill="#212529">{t}</text>'); lx+=32+len(t)*7.0+28
o.append(f'<text x="30" y="{H-22}" font-size="13" fill="#495057">(!) У этого модуля AD9226 D4 выведен на пад BIT9, D3 — на BIT8: подключать по сигналу. Пины 80 и 85 — линии слота SD, карту не вставлять.</text>')
o.append('</svg>')
EN={
 'OTR (АЦП)':'OTR (ADC)','CLK 61.44 МГц':'CLK 61.44 MHz','PA_EN (внутр., не трогать)':'PA_EN (internal, leave free)',
 'D4 · пад BIT9 (!)':'D4 · pad BIT9 (!)','D3 · пад BIT8 (!)':'D3 · pad BIT8 (!)',
 'Tang Nano 20K — вид сверху, USB слева (Pheme-RX)':'Tang Nano 20K — top view, USB on the left (Pheme-RX)',
 'Номер на пине — ножка FPGA. Подписи — что подключено. Серые — не используются. Все сигналы 3.3 В.':
   'Number on a pin = FPGA ball. Labels = what is connected. Grey = unused. All signals 3.3 V.',
 'пусто!':'empty!','→ к ESP32-S3':'→ to ESP32-S3','→ к AD9226':'→ to AD9226','D11…D0, BITn = пад модуля':'D11…D0, BITn = module pad',
 'данные АЦП':'ADC data','такт 61.44 МГц (тот же провод на CLK АЦП)':'61.44 MHz clock (same wire to ADC CLK)','OTR АЦП':'ADC OTR',
 'питание':'power','SDA → фронтенд':'SDA → front end','SCL → фронтенд':'SCL → front end','I2C платы фронтенда':'front-end board I2C','земля':'ground',
 '(!) У этого модуля AD9226 D4 выведен на пад BIT9, D3 — на BIT8: подключать по сигналу. Пины 80 и 85 — линии слота SD, карту не вставлять.':
   '(!) This AD9226 module puts D4 on pad BIT9 and D3 on BIT8: wire by signal. Pins 80 and 85 are SD slot lines: keep the microSD slot empty.'}
svg='\n'.join(o)
open(os.path.join(DOCS,'tang_pinout.svg'),'w').write(svg)
for k in sorted(EN,key=len,reverse=True): svg=svg.replace(k,EN[k])
assert not any('\u0400'<=c<='\u04ff' for c in svg), 'untranslated text left'
open(os.path.join(DOCS,'tang_pinout.en.svg'),'w').write(svg)
