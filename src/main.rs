mod app;
mod app_modes;
mod config;
mod footprint;
mod image;
mod laser;
mod listeners;
mod map;
mod marker;
mod pointcloud;
mod polygon;
mod pose;
mod ros;
mod transformation;
use futures::StreamExt;
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use clap::{value_parser, Arg, ArgAction, Command};
use colored::Colorize;
use crossterm::{
    event::{DisableMouseCapture, Event, EventStream, KeyCode, KeyModifiers},
    execute,
    terminal::{disable_raw_mode, LeaveAlternateScreen},
};
use dialoguer::Confirm;
use std::error::Error;
use tokio::signal::unix::{signal, SignalKind};
use tokio::sync::Notify;

fn restore_terminal() -> std::io::Result<()> {
    disable_raw_mode()?;
    execute!(
        std::io::stdout(),
        LeaveAlternateScreen,
        DisableMouseCapture,
        crossterm::cursor::Show
    )
}

/// Restores the terminal before a panic of the UI thread is printed.
fn install_panic_hook() {
    let ui_thread = std::thread::current().id();
    let default_hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        // A panic in a subscriber task does not end the UI, so leave the terminal alone.
        if std::thread::current().id() == ui_thread {
            let _ = restore_terminal();
        }
        default_hook(info);
    }));
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn Error>> {
    // Terminal initialization

    let matches = Command::new("termviz")
        .about("ROS visualization on the terminal")
        .arg(
            Arg::new("config")
                .long_help("Optional YAML file with a custom termviz configuration.")
                .value_parser(value_parser!(PathBuf)),
        )
        .arg(
            Arg::new("tf-wait-time")
                .long("tf-wait-time")
                .short('t')
                .action(ArgAction::Set)
                .default_value("1")
                .long_help("How long to wait for the robot pose TF on startup, in seconds.")
                .value_parser(value_parser!(u64)),
        )
        .after_help("More documentation can be found at: https://github.com/carzum/termviz")
        .get_matches();

    let (conf, config_path) = config::get_config(matches.get_one("config"))?;

    println!("Connecting to ROS...");
    ros::init("termviz")?;

    let mut key_to_input: HashMap<KeyCode, String> = conf
        .key_mapping
        .iter()
        .map(|(v, k)| match k.as_str() {
            "Enter" => (KeyCode::Enter, v.clone()),
            "Esc" => (KeyCode::Esc, v.clone()),
            "Space" => (KeyCode::Char(' '), v.clone()),
            _ => (KeyCode::Char(k.chars().next().unwrap()), v.clone()),
        })
        .collect();
    for i in 0..9 {
        key_to_input.insert(
            KeyCode::Char(std::char::from_digit(i, 10).unwrap()),
            i.to_string(),
        );
    }

    let tf = ros::tf_client();

    let mut passed_time = std::time::Duration::ZERO;
    let max_time = std::time::Duration::from_secs(*matches.get_one::<u64>("tf-wait-time").unwrap());
    let sleep_time = std::time::Duration::from_millis(100);

    println!("Waiting up to {}s for robot pose...", max_time.as_secs());
    let robot_pose_available = loop {
        if tf
            .lookup_transform(&conf.fixed_frame, &conf.robot_frame, ros::now())
            .is_ok()
        {
            break true;
        }
        std::thread::sleep(sleep_time);
        passed_time += sleep_time;
        if passed_time > max_time {
            break false;
        }
    };

    if !robot_pose_available {
        println!(
            "\n{}\n{}",
            "Robot pose is not being published on TF!".bold().red(),
            "termviz will display the robot at the origin of the map and you can set the pose from there."
        );
        if !Confirm::new()
            .with_prompt("\nContinue?")
            .interact()
            .unwrap()
        {
            Err("Aborting.")?;
        }
    }

    // Ctrl+C is a normal key in the UI, but a SIGINT until the terminal is in raw mode.
    let mut interrupt = signal(SignalKind::interrupt())?;
    let mut hangup = signal(SignalKind::hangup())?;
    let mut terminate = signal(SignalKind::terminate())?;
    let quit = Arc::new(Notify::new());
    let quit_sender = quit.clone();
    tokio::spawn(async move {
        tokio::select! {
            _ = interrupt.recv() => (),
            _ = hangup.recv() => (),
            _ = terminate.recv() => (),
        }
        quit_sender.notify_one();
        // A frozen terminal, such as a stalled SSH session, blocks the UI while it draws.
        tokio::time::sleep(Duration::from_secs(1)).await;
        app_modes::teleoperate::stop_robot();
        let _ = disable_raw_mode();
        std::process::exit(1);
    });

    println!("Initiating terminal");

    let rate = Duration::from_secs_f64(1.0 / conf.target_framerate as f64);

    // Dropping the app stops a moving robot, whichever way this function ends.
    let mut running_app = app::App::new(tf.clone(), conf, config_path);

    install_panic_hook();
    let mut terminal = running_app.init_terminal()?;

    let mut reader = EventStream::new();
    let result: Result<(), Box<dyn Error>> = loop {
        tokio::select! {
            _ = tokio::time::sleep(rate) => (),
            _ = quit.notified() => break Ok(()),
            maybe_event = reader.next() => match maybe_event {
                Some(Ok(Event::Key(key))) => {
                    if key.code == KeyCode::Char('c') && key.modifiers == KeyModifiers::CONTROL {
                        break Ok(());
                    }
                    match key_to_input.get(&key.code) {
                        Some(input) => running_app.handle_input(input),
                        None => running_app.handle_input(&app_modes::input::UNMAPPED.to_string()),
                    }
                }
                Some(Ok(_)) => (),
                Some(Err(e)) => break Err(e.into()),
                None => break Ok(()),
            }
        };
        running_app.run();
        if let Err(e) = terminal.draw(|f| running_app.draw(f)) {
            break Err(e.into());
        }
    };
    // Stop the robot first: restoring the terminal fails if the terminal is gone.
    drop(running_app);
    if restore_terminal().is_err() {
        // The terminal is gone. Returning would panic, because `Terminal` reports the error to it.
        std::process::exit(1);
    }
    result
}
