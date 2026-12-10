//! An agent run draws into a picture of its own, not into the window (decisions, section 8).
//!
//! macOS does not keep the picture of a window that other windows cover, so screenshots taken from the window came
//! out black whenever the agent's window sat behind other apps on the second display. Here every camera of the game
//! (the scene and, through it, the whole interface) renders into an offscreen image the size of the window, at its
//! scale factor; screenshots are taken from that image, and the window only shows it, one window pixel to one image
//! pixel, so a person who looks sees the game and the mouse lands where it would on the window.

use bevy::camera::visibility::RenderLayers;
use bevy::camera::{ImageRenderTarget, RenderTarget};
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureFormat};
use bevy::window::PrimaryWindow;

/// The picture an agent run draws into, and the screenshots are taken from.
#[derive(Resource, Clone)]
pub(crate) struct Screen(pub(crate) Handle<Image>);

impl Screen {
    /// A new, empty picture; [`fit`] sizes it to the window before the first frame is drawn.
    pub(super) fn new(images: &mut Assets<Image>) -> Self {
        let mut image = Image::new_target_texture(1, 1, TextureFormat::Bgra8UnormSrgb, None);
        // Drawn and read on the GPU only: no copy of its pixels is kept in main memory.
        image.data = None;
        // Each frame is drawn afresh, so a resize need not copy the old picture across.
        image.copy_on_resize = false;
        Self(images.add(image))
    }

    /// The picture as a render target, at the window's scale factor.
    pub(super) fn target(&self, scale_factor: f32) -> ImageRenderTarget {
        ImageRenderTarget { handle: self.0.clone(), scale_factor }
    }
}

/// The camera that shows the picture on the window.
#[derive(Component)]
pub(super) struct Display;

/// The window-sized sprite the display camera shows.
#[derive(Component)]
pub(super) struct Shown;

/// The layer only the display camera and its sprite are on, so nothing else (gizmos, other sprites) is drawn twice.
const DISPLAY_LAYER: usize = 31;

/// Makes the display camera and its sprite.
pub(super) fn spawn(mut commands: Commands, screen: Res<Screen>) {
    commands.spawn((
        Display,
        Camera2d,
        Camera { order: 1, clear_color: ClearColorConfig::Custom(Color::BLACK), ..default() },
        RenderLayers::layer(DISPLAY_LAYER),
    ));
    commands.spawn((
        Shown,
        Sprite { image: screen.0.clone(), custom_size: Some(Vec2::new(1280.0, 720.0)), ..default() },
        RenderLayers::layer(DISPLAY_LAYER),
    ));
}

/// The game's own cameras: every camera but the display.
type GameCameras<'w, 's> =
    Query<'w, 's, (Entity, &'static mut RenderTarget, Has<IsDefaultUiCamera>), (With<Camera>, Without<Display>)>;

/// Each frame, before anything is laid out or drawn: the picture takes the window's size, every game camera draws
/// into it at the window's scale factor (and carries the interface, so the HUD is in every screenshot), and the
/// sprite covers the window.
pub(super) fn fit(
    mut commands: Commands,
    screen: Res<Screen>,
    window: Query<&Window, With<PrimaryWindow>>,
    mut images: ResMut<Assets<Image>>,
    mut cameras: GameCameras,
    mut shown: Query<&mut Sprite, With<Shown>>,
) {
    let Ok(window) = window.single() else { return };
    let size = window.physical_size().max(UVec2::ONE);
    if images.get(&screen.0).is_some_and(|image| image.size() != size)
        && let Some(mut image) = images.get_mut(&screen.0)
    {
        image.resize(Extent3d { width: size.x, height: size.y, depth_or_array_layers: 1 });
    }
    let want = screen.target(window.scale_factor());
    for (camera, mut target, carries_ui) in &mut cameras {
        if !matches!(&*target, RenderTarget::Image(t) if *t == want) {
            *target = RenderTarget::Image(want.clone());
        }
        if !carries_ui {
            commands.entity(camera).insert(IsDefaultUiCamera);
        }
    }
    let logical = Some(window.size());
    for mut sprite in &mut shown {
        if sprite.custom_size != logical {
            sprite.custom_size = logical;
        }
    }
}
