#![no_std]
#![no_main]

use core::ptr::addr_of_mut;
use critical_section;
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::rng::Trng;
use esp_hal::system::{CpuControl, Stack};
use esp_rtos;
use esp_rtos::embassy::Executor;
use static_cell::StaticCell;

const TIMER_SPEED: Duration = Duration::from_micros(16666);
const CLOCK_SPEED: Duration = Duration::from_micros(2000);
static mut CLOCK_ACC: Duration = Duration::from_millis(0);

static ROM: &[u8] = include_bytes!("../../rom.ch8");

static mut KEYPAD: u16 = 0;
static mut DISPLAY: [u64; 32] = [0; 32]; // DISPLAY ISN'T IN MEM FOR EASIER EXPANDING TO SUPER-CHIP IF WILL HAPPEN ( IT USES 128x64)
static mut MEM: [u8; 4096] = [0; 4096];
static mut STACK: [u16; 32] = [0; 32];
static mut SP: usize = 0;
static mut PC: u16 = 0x200;
static mut V: [u8; 16] = [0; 16];
static mut I: u16 = 0;
static mut DT: u8 = 0;
static mut ST: u8 = 0;

static mut APP_CORE_STACK: Stack<16384> = Stack::new();
static EXECUTOR_CORE1: StaticCell<Executor> = StaticCell::new();

#[embassy_executor::task]
async fn emulator_task() {
    let mut tick = Instant::now();
    let trng = Trng::try_new().unwrap();
    unsafe { MEM[0x200..0x200 + ROM.len()].copy_from_slice(ROM) }
    loop {
        let now = Instant::now();
        let elapsed = now - tick;
        tick = now;
        unsafe {
            CLOCK_ACC += elapsed;
            while CLOCK_ACC >= CLOCK_SPEED {
                let pc = PC as usize;

                let opcode = u16::from_be_bytes([MEM[pc], MEM[(pc) + 1]]);

                exec(opcode, &trng);
                CLOCK_ACC -= CLOCK_SPEED
            }
        }

        Timer::after(Duration::from_micros(0)).await;
    }
}

#[embassy_executor::task]
async fn timer_task() {}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    esp_hal::system::software_reset();
}

unsafe fn exec(opcode: u16, trng: &Trng) {
    unsafe {
        PC = (PC + 2) & 0x0FFF;

        match opcode & 0xF000 {
            0x0000 => match opcode {
                0x00E0 => MEM[0xF00..0x1000].fill(0),
                0x00EE => {
                    if SP > 0 {
                        SP -= 1;
                        PC = STACK[SP];
                    }
                }
                _ => {}
            },
            0x1000 => PC = opcode & 0x0FFF,
            0x2000 => {
                STACK[SP] = PC;
                SP += 1;
                PC = opcode & 0x0FFF;
            }
            0x3000 => {
                let vx = V[((opcode & 0x0F00) >> 8) as usize];
                let nn = (opcode & 0x00FF) as u8;
                if vx == nn {
                    PC += 2;
                }
            }
            0x4000 => {
                let vx = V[((opcode & 0x0F00) >> 8) as usize];
                let nn = (opcode & 0x00FF) as u8;
                if vx != nn {
                    PC += 2;
                }
            }
            0x5000 => {
                let vx = V[((opcode & 0x0F00) >> 8) as usize];
                let vy = V[((opcode & 0x00F0) >> 4) as usize];
                if vx == vy {
                    PC += 2;
                }
            }
            0x6000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                V[x] = (opcode & 0x00FF) as u8;
            }
            0x7000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                V[x] = V[x].wrapping_add((opcode & 0x00FF) as u8);
            }
            0x8000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                let y = ((opcode & 0x00F0) >> 4) as usize;
                match opcode & 0x000F {
                    0x0 => V[x] = V[y],
                    0x1 => V[x] |= V[y],
                    0x2 => V[x] &= V[y],
                    0x3 => V[x] ^= V[y],
                    0x4 => {
                        let (res, carry) = V[x].overflowing_add(V[y]);
                        V[x] = res;
                        V[0xF] = carry as u8;
                    }
                    0x5 => {
                        let (res, borrow) = V[x].overflowing_sub(V[y]);
                        V[x] = res;
                        V[0xF] = !borrow as u8;
                    }
                    0x6 => {
                        V[0xF] = V[x] & 0x1;
                        V[x] >>= 1;
                    }
                    0x7 => {
                        let (res, borrow) = V[y].overflowing_sub(V[x]);
                        V[x] = res;
                        V[0xF] = !borrow as u8;
                    }
                    0x0E => {
                        V[0xF] = (V[x] & 0x80) >> 7;
                        V[x] <<= 1;
                    }
                    _ => {}
                }
            }
            0x9000 => {
                let vx = V[((opcode & 0x0F00) >> 8) as usize];
                let vy = V[((opcode & 0x00F0) >> 4) as usize];
                if vx != vy {
                    PC += 2;
                }
            }
            0xA000 => I = opcode & 0x0FFF,
            0xB000 => PC = (V[0] as u16 + (opcode & 0x0FFF)) & 0x0FFF,
            0xC000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                V[x] = (trng.random() as u8) & (opcode & 0x00FF) as u8;
            }
            0xD000 => {
                let vx = V[((opcode & 0x0F00) >> 8) as usize] as usize;
                let vy = V[((opcode & 0x00F0) >> 4) as usize] as usize;
                let height = (opcode & 0x000F) as usize;

                let x = vx % 64;
                let y = vy % 32;

                V[0xF] = 0;

                for row_offset in 0..height {
                    let py = (y + row_offset) % 32;
                    let sprite_byte = MEM[(I as usize) + row_offset] as u64;

                    let shifted_sprite = sprite_byte.rotate_right((x + 8) as u32);

                    if (DISPLAY[py] & shifted_sprite) != 0 {
                        V[0xF] = 1;
                    }

                    DISPLAY[py] ^= shifted_sprite;
                }
            }

            0xE000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                let key = V[x] & 0x0F;

                match opcode & 0x00FF {
                    0x9E => {
                        let is_pressed = (KEYPAD & (1 << key)) != 0;
                        if is_pressed {
                            PC += 2;
                        }
                    }
                    0xA1 => {
                        let is_pressed = (KEYPAD & (1 << key)) != 0;
                        if !is_pressed {
                            PC += 2;
                        }
                    }
                    _ => {}
                }
            }
            0xF000 => {
                let x = ((opcode & 0x0F00) >> 8) as usize;
                match opcode & 0x00FF {
                    0x07 => V[x] = DT,

                    0x0A => {
                        let mut pressed = false;
                        for i in 0..16 {
                            if unsafe { (KEYPAD & (1 << i)) != 0 } {
                                V[x] = i as u8;
                                pressed = true;
                                break;
                            }
                        }
                        if !pressed {
                            PC -= 2;
                            return;
                        }
                    }

                    0x15 => DT = V[x],

                    0x18 => ST = V[x],

                    0x1E => I = I.wrapping_add(V[x] as u16),

                    0x29 => {
                        I = (V[x] & 0x0F) as u16 * 5;
                    }

                    0x33 => {
                        MEM[I as usize] = V[x] / 100;
                        MEM[(I + 1) as usize] = (V[x] / 10) % 10;
                        MEM[(I + 2) as usize] = V[x] % 10;
                    }

                    0x55 => {
                        for i in 0..=x {
                            MEM[(I as usize) + i] = V[i];
                        }
                    }

                    0x65 => {
                        for i in 0..=x {
                            V[i] = MEM[(I as usize) + i];
                        }
                    }

                    _ => {}
                }
            }
            _ => {}
        }
    }
}

#[esp_rtos::main]
async fn main(core0_spawner: Spawner) {
    //
    // CONFIG
    //
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let timg0 = esp_hal::timer::timg::TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    // spawner.spawn(timer_task()).unwrap();

    let mut cpu_control = CpuControl::new(peripherals.CPU_CTRL);
    let cpu1_fnctn = || {
        let executor = EXECUTOR_CORE1.init(Executor::new());
        executor.run(|core1_spawner| {
            core1_spawner.spawn(emulator_task()).unwrap();
        });
    };
    let _guard =
        cpu_control.start_app_core(unsafe { &mut *addr_of_mut!(APP_CORE_STACK) }, cpu1_fnctn);

    core0_spawner.spawn(timer_task()).unwrap();
}
