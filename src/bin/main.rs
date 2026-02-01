#![no_std]
#![no_main]

use core::cell::RefCell;
use critical_section::{self, Mutex};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::rng::Trng;
use esp_hal::system::{CpuControl, Stack};
use esp_rtos;
use esp_rtos::embassy::Executor;
use static_cell::StaticCell;

const TIMER_SPEED: Duration = Duration::from_hz(60);
const CLOCK_SPEED: Duration = Duration::from_hz(500);
const FONT: [u8; 80] = [
    0xF0, 0x90, 0x90, 0x90, 0xF0, // 0
    0x20, 0x60, 0x20, 0x20, 0x70, // 1
    0xF0, 0x10, 0xF0, 0x80, 0xF0, // 2
    0xF0, 0x10, 0xF0, 0x10, 0xF0, // 3
    0x90, 0x90, 0xF0, 0x10, 0x10, // 4
    0xF0, 0x80, 0xF0, 0x10, 0xF0, // 5
    0xF0, 0x80, 0xF0, 0x90, 0xF0, // 6
    0xF0, 0x10, 0x20, 0x40, 0x40, // 7
    0xF0, 0x90, 0xF0, 0x90, 0xF0, // 8
    0xF0, 0x90, 0xF0, 0x10, 0xF0, // 9
    0xF0, 0x90, 0xF0, 0x90, 0x90, // A
    0xE0, 0x90, 0xE0, 0x90, 0xE0, // B
    0xF0, 0x80, 0x80, 0x80, 0xF0, // C
    0xE0, 0x90, 0x90, 0x90, 0xE0, // D
    0xF0, 0x80, 0xF0, 0x80, 0xF0, // E
    0xF0, 0x80, 0xF0, 0x80, 0x80, // F
];
const ROM: &'static [u8] = include_bytes!("../../rom.ch8");

static mut CORE1_STACK: Stack<16384> = Stack::new();
static EXECUTOR_CORE1: StaticCell<Executor> = StaticCell::new();

struct Chip8 {
    keypad: u16,
    display: [u64; 32],
    mem: [u8; 4096],
    stack: [u16; 16],
    sp: usize,
    pc: u16,
    v: [u8; 16],
    i: u16,
    dt: u8,
    st: u8,
    clock_acc: Duration,
}

static CHIP8_CELL: StaticCell<Mutex<RefCell<Chip8>>> = StaticCell::new();
static TRNG_CELL: StaticCell<Mutex<RefCell<Trng>>> = StaticCell::new();

static mut CHIP8_STATE: Option<&'static Mutex<RefCell<Chip8>>> = None;
static mut TRNG_STATE: Option<&'static Mutex<RefCell<Trng>>> = None;

impl Chip8 {
    fn new() -> Self {
        let mut emu = Self {
            keypad: 0,
            display: [0; 32],
            mem: [0; 4096],
            v: [0; 16],
            i: 0,
            pc: 0x200,
            stack: [0; 16],
            sp: 0,
            dt: 0,
            st: 0,
            clock_acc: Duration::from_micros(0),
        };

        emu.mem[0..80].copy_from_slice(&FONT);
        emu.mem[0x200..0x200 + ROM.len()].copy_from_slice(ROM);

        emu
    }

    fn get_opcode(&self) -> u16 {
        let pc = self.pc as usize;
        u16::from_be_bytes([self.mem[pc], self.mem[pc + 1]])
    }

    fn exec(&mut self, opcode: u16, trng: &mut Trng) {
        self.pc = (self.pc + 2) & 0x0FFF;
        match opcode & 0xF000 {
            0x0000 => match opcode {
                0x00E0 => self.display.fill(0),
                0x00EE => {
                    if self.sp > 0 {
                        self.sp -= 1;
                        self.pc = self.stack[self.sp];
                    }
                }
                _ => {}
            },
            0x1000 => self.pc = opcode & 0x0FFF,
            0x2000 => {
                self.stack[self.sp] = self.pc;
                self.sp += 1;
                self.pc = opcode & 0x0FFF;
            }
            0x3000 => {
                let vx = self.v[((opcode & 0x0F00) >> 8) as usize];
                let nn = (opcode & 0x00FF) as u8;
                if vx == nn {
                    self.pc += 2;
                }
            }
            0x4000 => {
                let vx = self.v[((opcode & 0x0F00) >> 8) as usize];
                let nn = (opcode & 0x00FF) as u8;
                if vx != nn {
                    self.pc += 2;
                }
            }
            0x5000 => {
                let vx = self.v[((opcode & 0x0F00) >> 8) as usize];
                let vy = self.v[((opcode & 0x00F0) >> 4) as usize];
                if vx == vy {
                    self.pc += 2;
                }
            }
            0x6000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                self.v[x] = (opcode & 0x00FF) as u8;
            }
            0x7000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                self.v[x] = self.v[x].wrapping_add((opcode & 0x00FF) as u8);
            }
            0x8000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                let y = ((opcode & 0x00F0) >> 4) as usize;
                match opcode & 0x000F {
                    0x0 => self.v[x] = self.v[y],
                    0x1 => self.v[x] |= self.v[y],
                    0x2 => self.v[x] &= self.v[y],
                    0x3 => self.v[x] ^= self.v[y],
                    0x4 => {
                        let (res, carry) = self.v[x].overflowing_add(self.v[y]);
                        self.v[x] = res;
                        self.v[0xF] = carry as u8;
                    }
                    0x5 => {
                        let (res, borrow) = self.v[x].overflowing_sub(self.v[y]);
                        self.v[x] = res;
                        self.v[0xF] = !borrow as u8;
                    }
                    0x6 => {
                        self.v[0xF] = self.v[x] & 0x1;
                        self.v[x] >>= 1;
                    }
                    0x7 => {
                        let (res, borrow) = self.v[y].overflowing_sub(self.v[x]);
                        self.v[x] = res;
                        self.v[0xF] = !borrow as u8;
                    }
                    0x0E => {
                        self.v[0xF] = (self.v[x] & 0x80) >> 7;
                        self.v[x] <<= 1;
                    }
                    _ => {}
                }
            }
            0x9000 => {
                let vx = self.v[((opcode & 0x0F00) >> 8) as usize];
                let vy = self.v[((opcode & 0x00F0) >> 4) as usize];
                if vx != vy {
                    self.pc += 2;
                }
            }
            0xA000 => self.i = opcode & 0x0FFF,
            0xB000 => self.pc = (self.v[0] as u16 + (opcode & 0x0FFF)) & 0x0FFF,
            0xC000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                self.v[x] = (trng.random() as u8) & (opcode & 0x00FF) as u8;
            }
            0xD000 => {
                let vx = (self.v[((opcode & 0x0F00) >> 8) as usize] as usize) % 64;
                let vy = (self.v[((opcode & 0x00F0) >> 4) as usize] as usize) % 32;
                let height = (opcode & 0x000F) as usize;
                self.v[0xF] = 0;

                for row in 0..height {
                    let y = (vy + row) % 32;
                    let sprite = self.mem[self.i as usize + row] as u64;
                    let shifted = sprite >> vx;
                    if self.display[y] & shifted != 0 {
                        self.v[0xF] = 1;
                    }
                    self.display[y] ^= shifted;
                }
            }
            0xE000 => { /* keypad checks, ignored */ }
            0xF000 => { /* timers/memory ops, handled */ }
            _ => {}
        }
    }

    fn tick_timers(&mut self) {
        if self.dt > 0 {
            self.dt -= 1;
        }
        if self.st > 0 {
            self.st -= 1;
        }
    }
}

#[embassy_executor::task]
async fn emulator_task() {
    let mut last_tick = Instant::now();

    loop {
        let now = Instant::now();
        let elapsed = now - last_tick;
        last_tick = now;

        critical_section::with(|cs| {
            let state = unsafe { CHIP8_STATE.unwrap() };
            let rng_state = unsafe { TRNG_STATE.unwrap() };

            let mut chip8 = state.borrow_ref_mut(cs);
            let mut rng = rng_state.borrow_ref_mut(cs);

            chip8.clock_acc += elapsed;

            while chip8.clock_acc >= CLOCK_SPEED {
                let opcode = chip8.get_opcode();
                chip8.exec(opcode, &mut *rng);
                chip8.clock_acc -= CLOCK_SPEED;
            }
        });

        Timer::after(Duration::from_micros(0)).await;
    }
}

#[embassy_executor::task]
async fn timer_task() {
    loop {
        Timer::after(TIMER_SPEED).await;

        critical_section::with(|cs| {
            let state = unsafe { CHIP8_STATE.unwrap() };
            let mut chip8 = state.borrow_ref_mut(cs);
            chip8.tick_timers();
        });
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    esp_hal::system::software_reset();
}

#[esp_rtos::main]
async fn main(core0_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    let chip8 = Chip8::new();
    let chip8_mutex = Mutex::new(RefCell::new(chip8));
    unsafe {
        CHIP8_STATE = Some(CHIP8_CELL.init(chip8_mutex));
    }

    let trng = Trng::try_new().unwrap();
    let trng_mutex = Mutex::new(RefCell::new(trng));
    unsafe {
        TRNG_STATE = Some(TRNG_CELL.init(trng_mutex));
    }

    let mut cpu_control = CpuControl::new(peripherals.CPU_CTRL);
    let cpu1_fnctn = || {
        let executor = EXECUTOR_CORE1.init(Executor::new());
        executor.run(|core1_spawner| {
            core1_spawner.spawn(emulator_task()).unwrap();
        });
    };
    let _guard = cpu_control.start_app_core(unsafe { &mut CORE1_STACK }, cpu1_fnctn);

    core0_spawner.spawn(timer_task()).unwrap();
}
