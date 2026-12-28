using System.Drawing;

namespace OpenBve
{
    /// <summary>Contains color schemes for different UI themes</summary>
    public static class ThemeManager
    {
        /// <summary>The current active theme</summary>
        public static ThemeType CurrentTheme { get; private set; } = ThemeType.Light;

        /// <summary>Light theme colors</summary>
        public static class LightTheme
        {
            public static readonly Color FormBackground = Color.White;
            public static readonly Color PanelBackground = Color.FromArgb(240, 240, 240);
            public static readonly Color ControlBackground = Color.White;
            public static readonly Color BorderColor = Color.FromArgb(213, 223, 229);
            public static readonly Color TextColor = Color.Black;
            public static readonly Color SubTextColor = Color.FromArgb(64, 64, 64);
            public static readonly Color ButtonBackground = SystemColors.ButtonFace;
            public static readonly Color ButtonBorder = Color.FromArgb(173, 173, 173);
            public static readonly Color ButtonHover = Color.FromArgb(229, 241, 251);
            public static readonly Color ButtonPress = Color.FromArgb(204, 228, 247);
            public static readonly Color AccentColor = Color.FromArgb(0, 120, 215);
            public static readonly Color TabBackground = Color.FromArgb(245, 245, 245);
            public static readonly Color TabSelected = Color.White;
            public static readonly Color ListBackground = Color.White;
            public static readonly Color ListAlternate = Color.FromArgb(248, 248, 248);
        }

        /// <summary>Dark theme colors</summary>
        public static class DarkTheme
        {
            public static readonly Color FormBackground = Color.FromArgb(32, 32, 32);
            public static readonly Color PanelBackground = Color.FromArgb(45, 45, 48);
            public static readonly Color ControlBackground = Color.FromArgb(37, 37, 38);
            public static readonly Color BorderColor = Color.FromArgb(63, 63, 70);
            public static readonly Color TextColor = Color.FromArgb(241, 241, 241);
            public static readonly Color SubTextColor = Color.FromArgb(192, 192, 192);
            public static readonly Color ButtonBackground = Color.FromArgb(37, 37, 38);
            public static readonly Color ButtonBorder = Color.FromArgb(63, 63, 70);
            public static readonly Color ButtonHover = Color.FromArgb(52, 52, 54);
            public static readonly Color ButtonPress = Color.FromArgb(27, 27, 28);
            public static readonly Color AccentColor = Color.FromArgb(0, 122, 204);
            public static readonly Color TabBackground = Color.FromArgb(41, 41, 41);
            public static readonly Color TabSelected = Color.FromArgb(37, 37, 38);
            public static readonly Color ListBackground = Color.FromArgb(37, 37, 38);
            public static readonly Color ListAlternate = Color.FromArgb(42, 42, 42);
        }

        /// <summary>Sets the current theme</summary>
        /// <param name="theme">The theme to apply</param>
        public static void SetTheme(ThemeType theme)
        {
            CurrentTheme = theme;
        }

        /// <summary>Gets the current theme's form background color</summary>
        public static Color GetFormBackground()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.FormBackground : LightTheme.FormBackground;
        }

        /// <summary>Gets the current theme's panel background color</summary>
        public static Color GetPanelBackground()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.PanelBackground : LightTheme.PanelBackground;
        }

        /// <summary>Gets the current theme's control background color</summary>
        public static Color GetControlBackground()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.ControlBackground : LightTheme.ControlBackground;
        }

        /// <summary>Gets the current theme's border color</summary>
        public static Color GetBorderColor()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.BorderColor : LightTheme.BorderColor;
        }

        /// <summary>Gets the current theme's text color</summary>
        public static Color GetTextColor()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.TextColor : LightTheme.TextColor;
        }

        /// <summary>Gets the current theme's subtext color</summary>
        public static Color GetSubTextColor()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.SubTextColor : LightTheme.SubTextColor;
        }

        /// <summary>Gets the current theme's button background color</summary>
        public static Color GetButtonBackground()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.ButtonBackground : LightTheme.ButtonBackground;
        }

        /// <summary>Gets the current theme's button border color</summary>
        public static Color GetButtonBorder()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.ButtonBorder : LightTheme.ButtonBorder;
        }

        /// <summary>Gets the current theme's button hover color</summary>
        public static Color GetButtonHover()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.ButtonHover : LightTheme.ButtonHover;
        }

        /// <summary>Gets the current theme's button press color</summary>
        public static Color GetButtonPress()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.ButtonPress : LightTheme.ButtonPress;
        }

        /// <summary>Gets the current theme's accent color</summary>
        public static Color GetAccentColor()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.AccentColor : LightTheme.AccentColor;
        }

        /// <summary>Gets the current theme's tab background color</summary>
        public static Color GetTabBackground()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.TabBackground : LightTheme.TabBackground;
        }

        /// <summary>Gets the current theme's selected tab color</summary>
        public static Color GetTabSelected()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.TabSelected : LightTheme.TabSelected;
        }

        /// <summary>Gets the current theme's list background color</summary>
        public static Color GetListBackground()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.ListBackground : LightTheme.ListBackground;
        }

        /// <summary>Gets the current theme's list alternate row color</summary>
        public static Color GetListAlternate()
        {
            return CurrentTheme == ThemeType.Dark ? DarkTheme.ListAlternate : LightTheme.ListAlternate;
        }

        /// <summary>Toggles between light and dark theme</summary>
        public static void ToggleTheme()
        {
            SetTheme(CurrentTheme == ThemeType.Light ? ThemeType.Dark : ThemeType.Light);
        }
    }
}